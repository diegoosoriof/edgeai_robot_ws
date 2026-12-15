"""Start the real Edge console and four SSH protocol clients against an isolated local receiver."""

import csv
import json
import os
import re
import subprocess
import time
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
from hashlib import sha256
from pathlib import Path
from types import SimpleNamespace

from edgeai_aruco.stage1_export import export_stage1

from edgeai_rescue.part2_link import ROSTER, RobotLink, check_command, check_state
from edgeai_rescue.part2_robot import FILES, download

import pytest

import yaml


RUN = '20261212T181313Z_cae08c9c'
STATION = Path(__file__).resolve().parents[3] / 'edge_node/start.sh'
STARTS = {'robot1': [1., 1., 0.], 'robot2': [5., 1., 0.], 'robot3': [1., 5., 0.], 'robot4': [5., 5., 0.]}


@pytest.fixture
def frozen(tmp_path, monkeypatch):
    """Provide one immutable four-robot submission and an SSH stand-in restricted to this directory."""
    ssh = tmp_path / 'ssh'
    ssh.write_text("""#!/bin/sh
set -eu
while [ "$#" -gt 2 ]; do shift; done
[ "$1" = test-edge ] || exit 99
exec sh -c "$2"
""")
    ssh.chmod(0o700)
    monkeypatch.setenv('PATH', str(tmp_path), prepend=os.pathsep)
    monkeypatch.delenv('PYTHONPATH', raising=False)
    monkeypatch.delenv('EDGEAI_SSH_CONTROL', raising=False)
    monkeypatch.setenv('HOME', str(tmp_path))
    monkeypatch.setenv('EDGEAI_EDGE_ROOT', str(tmp_path / 'team'))
    directory = tmp_path / 'team/runs' / RUN
    directory.mkdir(parents=True)
    origin = SimpleNamespace(orientation=SimpleNamespace(x=0., y=0., z=0., w=1.),
                             position=SimpleNamespace(x=0., y=0.))
    grid = SimpleNamespace(header=SimpleNamespace(frame_id='map'), data=[0] * 3600,
                           info=SimpleNamespace(width=60, height=60, resolution=.1, origin=origin))
    robots = [{'robot_id': r, 'x': x, 'y': y, 'yaw': a, 'stamp_s': 5., 'status': 'localized'}
              for r, (x, y, a) in STARTS.items()]
    targets = [{'target_id': 'S1', 'marker_id': 1, 'type': 'single_rescue', 'x': 2., 'y': 1.,
                'robots_required': 1, 'stamp_s': 2.}]
    bundle = export_stage1(directory / 'submission', grid, 5., targets, robots)
    (directory / 'frozen.sha256').write_text(''.join(f'{sha256(f.read_bytes()).hexdigest()}  {f.name}\n'
                                                     for f in bundle.iterdir()))
    return directory


def test_download_verifies_all_four_files_and_never_replaces_cache(frozen, tmp_path):
    """A target-only change cannot silently keep using the same map revision."""
    cache = tmp_path / 'cache'
    path, revision = download('test-edge', RUN, cache)
    assert yaml.safe_load(path.read_text())['map_revision'] == revision
    assert (path, revision) == download('test-edge', RUN, cache)
    assert all((path.parents[1] / k).read_bytes() == (frozen / k).read_bytes() for k in FILES)
    (path.parent / 'targets.csv').write_text('edited')
    with pytest.raises(ValueError, match='cached'):
        download('test-edge', RUN, cache)
    (frozen / 'submission/robots.csv').write_text('edited')
    with pytest.raises(ValueError, match='Checksum'):
        download('test-edge', RUN, cache)
    with pytest.raises(ValueError, match='run ID'):
        download('test-edge', '../other', cache)


def sample(robot):
    """Report one stationary base with no outstanding goal."""
    return {'ready': True, 'stamp_ns': time.time_ns(), 'pose': STARTS[robot], 'linear': 0., 'angular': 0.,
            'stopped_s': 3., 'goal_id': None, 'status': 'IDLE', 'route': None}


def test_invalid_command_and_telemetry():
    """Never release motion on a WAIT, malformed path or nonfinite observation."""
    with pytest.raises(ValueError):
        check_command({'mode': 'WAIT', 'goal': {'id': 42}, 'permit': None})
    with pytest.raises(ValueError):
        check_state(dict(sample('robot1'), pose=[float('nan'), 0., 0.]))
    with pytest.raises(ValueError):
        check_state(dict(sample('robot1'), status='ACTIVE', goal_id=3,
                         route={'id': 1, 'goal_id': 2, 'poses': [[2., 3., 0.]]}))


@pytest.mark.parametrize('fault', ['operator', 'disconnect'])
def test_four_channels_issue_permit_only_after_start_and_retire_on_stop(frozen, tmp_path, fault):
    """Exercise the actual Edge interface, relay subprocesses, deadline, reports and failure path."""
    before = {name: (frozen / name).read_bytes() for name in FILES}
    revision = yaml.safe_load(before['submission/map.yaml'])['map_revision']
    digest = sha256(before['frozen.sha256']).hexdigest()
    console = tmp_path / 'console.log'
    with ExitStack() as stack:
        output = stack.enter_context(console.open('w'))
        server = subprocess.Popen([str(STATION), 'part2', '--run-id', RUN], cwd=tmp_path, stdin=subprocess.PIPE,
                                  stdout=output, stderr=subprocess.STDOUT)
        stack.callback(server.stdin.close)
        stack.callback(server.wait, timeout=5)
        stack.callback(server.terminate)

        def until(condition):
            end = time.monotonic() + 8
            while not condition():
                assert server.poll() is None and time.monotonic() < end, console.read_text()
                time.sleep(.015)

        until(lambda: 'waiting on Edge' in console.read_text())
        with pytest.raises(RuntimeError):
            RobotLink('test-edge', 'robot1', RUN, revision, submission_sha256='0'*64)
        links = {}
        for name in ROSTER:
            links[name] = RobotLink('test-edge', name, RUN, revision, submission_sha256=digest)
            stack.callback(links[name].close)
        with pytest.raises(RuntimeError):
            RobotLink('test-edge', 'robot2', RUN, revision, submission_sha256=digest)
        pool = stack.enter_context(ThreadPoolExecutor(max_workers=4))

        def exchange(goal=None):
            def send(robot):
                state = sample(robot)
                if goal and robot == 'robot1':
                    route = {'id': 42, 'goal_id': goal['id'], 'poses': [state['pose'], goal['pose']]}
                    state.update(goal_id=goal['id'], status='ACTIVE', route=route)
                return robot, links[robot].exchange(state)
            return dict(pool.map(send, links))

        # Stale operator text and a complete set of observations cannot by themselves start motion.
        server.stdin.write(b'START wrong-code\n')
        server.stdin.flush()
        assert all(c['mode'] == 'WAIT' and c['goal'] is None for c in exchange().values())
        until(lambda: 'signal type START' in console.read_text())
        text = re.search('START [a-f0-9]{6}', console.read_text())[0]
        server.stdin.write((text + '\n').encode())
        server.stdin.flush()
        for _ in range(50):
            commands = exchange()
            if commands['robot1']['mode'] == 'RUN':
                break
            time.sleep(.04)
        goal = commands['robot1']['goal']
        assert goal['target_id'] == 'S1' and commands['robot1']['permit'] is None
        commands = exchange(goal)
        assert commands['robot1']['permit'] == {'route_id': 42, 'first_pose': 0, 'granted': True}
        assert all(commands[r]['goal'] is None for r in ROSTER[1:])
        if fault == 'operator':
            server.stdin.write(b'STOP\n')
            server.stdin.flush()
        else:
            links.pop('robot3').close()
        until(lambda: 'STOP —' in console.read_text())
        assert all(c['mode'] == 'STOP' and c['permit'] is None for c in exchange(goal).values())
        assert server.wait(timeout=5) == 1
        directory = next((frozen / 'part2').iterdir())
        assert json.loads((directory / 'summary.json').read_text())['tasks']['S1']['state'] == 'STOPPED'
        with (directory / 'submission/robots.csv').open() as stream:
            rows = {row['robot_id']: row for row in csv.DictReader(stream)}
            assert set(rows) == set(ROSTER)
            if fault == 'disconnect':
                assert rows['robot3']['status'] == 'unavailable' and not rows['robot3']['x']
        assert (directory / 'submission/rescue_results.csv').is_file()
        assert (directory / 'submission/task_allocation.csv').is_file()
        assert before == {name: (frozen / name).read_bytes() for name in FILES}
