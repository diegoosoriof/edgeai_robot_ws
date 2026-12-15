"""Record the draft Stage 2 submission using the official start as the time origin."""

import csv
import json
from pathlib import Path
from tempfile import TemporaryDirectory


def _write(directory, name, columns, rows):
    with (directory / name).open('x', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(columns)
        writer.writerows(rows)


def export_results(session):
    """Freeze progress even on timeout or lost contact. Never fill gaps from the initial poses."""
    progress = session.dispatch.results if session.dispatch else {}
    tasks = progress.get('tasks', {})
    elapsed = max(0., (session.end_ns - session.start_ns) / 1e9)
    summary = {**session.identity, **progress, 'reason': session.reason,
               'elapsed_s': elapsed, 'started_ns': session.start_ns}
    allocations, rescues, robots = [], [], []
    for name in sorted(session.snapshot['targets']):
        task = tasks.get(name, {})
        for robot in task.get('robots', []):
            allocations.append((name, robot, session.assigned_s, task['dispatched_s']))
        result = task.get('state', 'UNASSIGNED')
        if result not in ('COMPLETED', 'UNASSIGNED'):
            result = 'STOPPED'
            task['state'] = result
        rescues.append((name, ' '.join(task.get('robots', [])), result, task.get('completed_s'), task.get('held_s')))
    for robot in sorted(session.snapshot['robots']):
        state = session.states.get(robot)
        if (state and state['ready'] and state['stamp_ns'] >= session.start_ns
                and 0 <= session.end_ns - state['stamp_ns'] <= 500_000_000):
            stamp = (state['stamp_ns'] - session.start_ns) / 1e9
            stopped = state['stopped_s'] >= .3 and state['linear'] <= .01 and abs(state['angular']) <= .02
            status = 'stationary' if stopped else 'stop_unconfirmed'
            robots.append((robot, *state['pose'], status, stamp, 'map', session.identity['map_revision']))
        else:
            robots.append((robot, None, None, None, 'unavailable', None, 'map', session.identity['map_revision']))
    with TemporaryDirectory(dir=session.directory) as tmp:
        stage = Path(tmp) / 'submission'
        stage.mkdir()
        _write(stage, 'task_allocation.csv', ('target_id', 'robot_id', 'assigned_s', 'dispatched_s'), allocations)
        _write(stage, 'rescue_results.csv', ('target_id', 'robot_ids', 'status', 'completed_s', 'held_s'), rescues)
        _write(stage, 'robots.csv', ('robot_id', 'x', 'y', 'yaw', 'status', 'stamp_s',
                                     'frame_id', 'map_revision'), robots)
        (session.directory / 'summary.json').write_text(json.dumps(summary, allow_nan=False, indent=2) + '\n')
        stage.rename(session.directory / 'submission')
    print(f"Part 2 records frozen at {session.directory / 'submission'}", flush=True)
