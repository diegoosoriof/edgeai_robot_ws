"""Use the robot exporter and the actual Edge handoff, with no ROS nodes."""

import json
import math
from types import SimpleNamespace

import numpy as np
import pytest

from edgeai_aruco.stage1_export import export_stage1
from edgeai_rescue.geometry import Pose2D
from edgeai_rescue.stage1_handoff import read_stage1
from edgeai_rescue.stage2_plan import FOOTPRINT, plan_submission


def _submission(tmp_path, targets, starts, cells=None):
    # Rotate the map by a quarter turn and translate its lower-left corner.
    def world(x, y):
        return {'x': 3. - y, 'y': -2. + x}

    rotation = SimpleNamespace(x=0., y=0., z=math.sin(math.pi / 4), w=math.cos(math.pi / 4))
    origin = SimpleNamespace(position=SimpleNamespace(**world(0., 0.)), orientation=rotation)
    if cells is None:
        cells = np.zeros((80, 100), dtype=int)
    info = SimpleNamespace(origin=origin, height=cells.shape[0], width=cells.shape[1], resolution=.05)
    grid = SimpleNamespace(header=SimpleNamespace(frame_id='survey'), info=info, data=cells.ravel())
    targets = [{'target_id': name, 'marker_id': i, **world(x, y), 'robots_required': count,
                'type': 'single_rescue' if count == 1 else 'cooperative_rescue', 'stamp_s': 2.}
               for i, (name, x, y, count) in enumerate(targets)]
    robots = [{'robot_id': f'robot{i}', **world(*start), 'yaw': 0., 'status': 'localized', 'stamp_s': 6.}
              for i, start in enumerate(starts, 1)]
    robots.extend({'robot_id': f'robot{i}', 'status': 'unavailable'} for i in range(len(robots) + 1, 5))
    return export_stage1(tmp_path / 'submission', grid, 7., targets, robots)


def test_plan_real_submission_uses_frozen_map_and_schedules_distinct_cooperative_goals(tmp_path):
    directory = _submission(tmp_path, [('A9', 1., 1., 1), ('Z25', 4., 3., 2)],
                            [(.5, .5), (3.4, 3.4), (4.4, 2.6), (1., 3.)])
    before = {path.name: path.read_bytes() for path in directory.iterdir()}
    plan = plan_submission(directory)
    grid, snapshot = read_stage1(directory)
    assert plan['map_revision'] == snapshot['map_revision'] and plan['frame_id'] == 'survey'
    assert not plan['skipped'] and not plan['excluded_robots']
    assert plan['queues'] == {'robot1': ['A9'], 'robot2': ['Z25'], 'robot3': ['Z25'], 'robot4': []}
    for task in plan['tasks']:
        target = snapshot['targets'][task['target_id']]
        assert target['center'] == task['center']
        assert task['hold_s'] == 10.
        assert task['estimated_finish_s'] == pytest.approx(task['estimated_start_s'] + 10.)
        assert len(task['goals']) == target['robots_required']
        positions = []
        for goal in task['goals'].values():
            pose = Pose2D(**goal)
            assert grid.pose_is_free(pose, FOOTPRINT, padding=.015)
            assert math.dist(target['center'], (pose.x, pose.y)) < task['radius_m']
            positions.append((pose.x, pose.y))
        if len(positions) == 2:
            assert math.dist(*positions) >= .64
    assert json.loads(json.dumps(plan, allow_nan=False)) == plan
    assert {path.name: path.read_bytes() for path in directory.iterdir()} == before


@pytest.mark.parametrize('wall', [-1, 100])
def test_unknown_strip_and_narrow_door_do_not_count_as_routes(tmp_path, wall):
    cells = np.zeros((80, 100), dtype=int)
    cells[:, 50] = wall
    if wall == 100:
        cells[37:43, 50] = 0  # A 30 cm gap is too narrow.
    directory = _submission(tmp_path, [('near', 1., 2., 1), ('far', 4., 2., 1)],
                            [(.6, 1.), (.6, 3.)], cells)
    plan = plan_submission(directory)
    assert [item['target_id'] for item in plan['tasks']] == ['near']
    assert set(plan['skipped']) == {'far'}


def test_incomplete_pose_set_skips_pair_and_reuses_one_robot_in_order(tmp_path):
    directory = _submission(tmp_path, [('pair', 2., 2., 2), ('a', 1., 1., 1), ('b', 4., 3., 1)],
                            [(1.2, 1.5), (-1., 0.)])
    plan = plan_submission(directory)
    assert set(plan['excluded_robots']) == {'robot2', 'robot3', 'robot4'}
    assert set(plan['skipped']) == {'pair'}
    assert plan['queues']['robot1'] == ['a', 'b']
    first, second = plan['tasks']
    assert second['estimated_start_s'] >= first['estimated_finish_s']


def test_nearby_map_returns_at_start_flag_a_live_departure_check(tmp_path):
    cells = np.zeros((80, 100), dtype=int)
    cells[20, 23] = 100
    plan = plan_submission(_submission(tmp_path, [('marker', 3., 2., 1)], [(1., 1.)], cells))
    assert plan['start_checks'] == ['robot1']
    assert plan['queues']['robot1'] == ['marker']


def test_empty_snapshot_and_tampered_map(tmp_path):
    directory = _submission(tmp_path, [], [])
    plan = plan_submission(directory)
    assert plan['tasks'] == [] and plan['estimated_duration_s'] == 0.
    assert len(plan['excluded_robots']) == 4
    (directory / 'map.pgm').write_bytes(b'invalid')
    with pytest.raises(ValueError, match='revision'):
        plan_submission(directory)
