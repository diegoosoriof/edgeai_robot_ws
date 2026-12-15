"""Rehearse the same SSH payloads entirely inside a disposable local account directory."""

import json
import os
import subprocess
import time
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import patch

from edgeai_aruco import parked_edge, stage1_upload
from edgeai_aruco.stage1_export import export_stage1

from edgeai_rescue import part2_robot
from edgeai_rescue.edge_snapshot import status
from edgeai_rescue.part2_dispatch import Dispatcher


def _dispatch(plan, robots):
    """Rehearse route permits and both holding rules with in-memory feedback and a virtual clock."""
    controller = Dispatcher(plan)
    now = time.time_ns()
    states = {}
    for name, row in robots.items():
        states[name] = {'ready': True, 'stamp_ns': now, 'pose': [row['pose'][k] for k in ('x', 'y', 'yaw')],
                        'linear': 0., 'angular': 0., 'stopped_s': 1., 'goal_id': None, 'status': 'IDLE', 'route': None}
    for step in range(125):
        commands = controller.tick(now, states)
        if controller.done:
            return
        now += 100_000_000
        for name, command in commands.items():
            state = states[name]
            state['stamp_ns'] = now
            state['stopped_s'] += .1
            goal = command['goal']
            if not goal:
                state.update(status='IDLE', goal_id=None, route=None)
            elif state['status'] == 'IDLE':
                if command['permit'] is not None:
                    raise ValueError('A robot was permitted before requesting a route')
                route = {'id': now, 'goal_id': goal['id'], 'poses': [state['pose'], goal['pose']]}
                state.update(status='ACTIVE', goal_id=goal['id'], route=route)
            elif state['status'] == 'ACTIVE' and (command['permit'] or {}).get('granted'):
                state.update(status='SUCCEEDED', pose=goal['pose'], stopped_s=0., route=None)
    raise ValueError('Offline navigation feedback did not complete both rescues')


def _local_transfer(target, command, data=b'', **kwargs):
    """Run the actual receiver on this machine, without invoking any SSH client."""
    if target != 'offline-test':
        raise ValueError('Unexpected destination in self-test')
    result = subprocess.run(['sh', '-ec', command], input=data, capture_output=True, timeout=15)
    if result.returncode:
        raise RuntimeError(result.stderr.decode(errors='replace'))
    return result.stdout


def _upload(directory):
    run = directory / '20261212T181313Z_cae08c9c'
    run.mkdir()
    origin = SimpleNamespace(orientation=SimpleNamespace(x=0., y=0., z=0., w=1.),
                             position=SimpleNamespace(x=0., y=0.))
    grid = SimpleNamespace(header=SimpleNamespace(frame_id='map'), data=[0] * 3600,
                           info=SimpleNamespace(width=60, height=60, resolution=.1, origin=origin))
    robot = {'robot_id': 'robot1', 'x': 1., 'y': 1., 'yaw': 0., 'stamp_s': 4.9, 'status': 'localized'}
    targets = [
        {'target_id': 'S1', 'marker_id': 1, 'type': 'single_rescue', 'x': 2., 'y': 2.,
         'robots_required': 1, 'stamp_s': 2.},
        {'target_id': 'C1', 'marker_id': 2, 'type': 'cooperative_rescue', 'x': 4., 'y': 4.,
         'robots_required': 2, 'stamp_s': 3.},
    ]
    bundle = export_stage1(run / 'submission', grid, 5., targets, [robot],
                           organizer_transform={'frame_id': 'test', 'pose': [0., 0., 0.]})
    (run / 'timing_summary.json').write_text(json.dumps({'started_ns': time.time_ns() - 10_000_000_000}))
    stage1_upload.upload_snapshot(bundle, 'offline-test')
    return run.name


def rehearse(watch):
    """Include checksums, isolated map downloads, missing reports, final CSVs and planning."""
    with TemporaryDirectory(prefix='edgeai-test-') as tmp, patch.dict(
            os.environ, HOME=tmp, EDGEAI_EDGE_ROOT='', EDGEAI_SSH_CONTROL=''), patch.object(
            stage1_upload, 'run_ssh', _local_transfer), patch.object(parked_edge, 'run_ssh', _local_transfer):
        home = Path(tmp)
        root = home / 'edgeai-stage1'
        run_id = _upload(home)
        for robot, x, y in (('robot2', 5., 1.), ('robot3', 1., 5.), ('robot4', 5., 5.)):
            if status(root)['ready']:
                raise ValueError('Premature readiness before receiving all poses')
            run, revision = parked_edge.fetch_map('offline-test', 'current', home / robot)
            if run != run_id:
                raise ValueError('Downloaded the wrong map')
            now = time.time_ns()
            parked_edge.send_report('offline-test', {
                'robot_id': robot, 'run_id': run, 'map_revision': revision, 'frame_id': 'map',
                'status': 'localized', 'stationary': True, 'x': x, 'y': y, 'yaw': 0.,
                'stamp_ns': now, 'reported_ns': now,
            })
        if not status(root)['ready']:
            raise ValueError('Missing pose after the simulated uploads')
        path = watch(root, current=True)
        plan = json.loads(path.read_text())
        results = {task['target_id']: len(task['goals']) for task in plan['tasks']}
        if results != {'S1': 1, 'C1': 2} or not status(root)['frozen']:
            raise ValueError('Unexpected plan or missing frozen submission')
        with patch.object(part2_robot, 'run_ssh', _local_transfer):
            _, frozen_revision = part2_robot.download('offline-test', run_id, home / 'part2')
        if frozen_revision != revision:
            raise ValueError('Part 2 received a different map')
        _dispatch(plan, status(root)['robots'])
    print('PASS. Verified the upload, three map downloads, four poses, Part 2 download, '
          'reservations and both hold types offline.')
