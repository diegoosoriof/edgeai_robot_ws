"""Check shared midterm assets, prepared map and safe rescue poses together."""

import math
from pathlib import Path

import numpy as np
import pytest
import yaml

from edgeai_rescue.configuration import load_mission_config
from edgeai_rescue.geometry import OccupancyGrid, Pose2D, polygon_at, polygons_overlap, validate_goals
from edgeai_rescue.reference_map import generate
from edgeai_rescue.robot_model import describe_robot


PACKAGE = Path(__file__).resolve().parents[1]
ARENA = PACKAGE.parent / 'edgeai_robot_description'


def test_default_mission_uses_shared_robot_and_target_specifications():
    config = load_mission_config(PACKAGE / 'config/mission.yaml', ARENA)
    assert config['robots'] == yaml.safe_load((ARENA / 'config/rescue_robots.yaml').read_text())
    targets = yaml.safe_load((ARENA / 'config/rescue_targets.yaml').read_text())['targets']
    for name, target in targets.items():
        assert all(config['targets'][name][key] == value for key, value in target.items())
    assert config['targets']['S1']['robots'] == ['robot2']
    assert set(config['targets']['C1']['robots']) == {'robot1', 'robot2'}


def test_custom_mission_can_override_defaults(tmp_path):
    custom = yaml.safe_load((PACKAGE / 'config/mission.yaml').read_text())
    custom['robots'] = {'robot1': {'x': .5, 'y': .5, 'yaw': 0}}
    custom['targets']['S1']['hold_seconds'] = 12.
    path = tmp_path / 'mission.yaml'
    path.write_text(yaml.safe_dump(custom))
    config = load_mission_config(path, ARENA)
    assert config['robots'] == custom['robots']
    assert config['targets']['S1']['hold_seconds'] == 12.
    assert config['targets']['C1']['hold_seconds'] == 10.


def test_prepared_map_matches_shared_world_and_rescue_slots_are_safe(tmp_path):
    data, metadata = generate(ARENA / 'worlds/rescue_arena.sdf', ARENA / 'models',
                              tmp_path / 'rescue_reference')
    assert (tmp_path / 'rescue_reference.pgm').read_bytes() == (PACKAGE / 'maps/rescue_reference.pgm').read_bytes()
    assert metadata == yaml.safe_load((PACKAGE / 'maps/rescue_reference.yaml').read_text())
    grid = OccupancyGrid(data, metadata['resolution'], metadata['origin'])
    _, footprint = describe_robot(ARENA / 'urdf/edgeai_robot_real.urdf.xacro', 'robot1')
    config = load_mission_config(PACKAGE / 'config/mission.yaml', ARENA)
    starts = [Pose2D(**pose) for pose in config['robots'].values()]
    for pose in starts:
        assert grid.pose_is_free(pose, footprint, padding=.015)
        points = polygon_at(pose, footprint)
        assert np.all(points >= [0, 0]) and np.all(points <= [2.7, 1.0])
    assert not polygons_overlap(*(polygon_at(pose, footprint) for pose in starts), clearance=.08)
    for target in config['targets'].values():
        validate_goals(target, grid, footprint)


def test_executor_slots_staging_and_extra_robot_starts_are_safe(tmp_path):
    from edgeai_rescue.geometry import staging_poses, target_slots
    data, metadata = generate(ARENA / 'worlds/rescue_arena.sdf', ARENA / 'models', tmp_path / 'map')
    grid = OccupancyGrid(data, metadata['resolution'], metadata['origin'])
    _, footprint = describe_robot(ARENA / 'urdf/edgeai_robot_real.urdf.xacro', 'robot1')
    config = load_mission_config(PACKAGE / 'config/mission.yaml', ARENA, num_robots=4)
    assert list(config['robots']) == ['robot1', 'robot2', 'robot3', 'robot4']
    starts = [Pose2D(**pose) for pose in config['robots'].values()]
    np.testing.assert_allclose([pose.x for pose in starts], [.45, 1.10, 1.75, 2.40])
    for index, pose in enumerate(starts):
        np.testing.assert_allclose([pose.y, pose.yaw], [.50, np.pi/2])
        points = polygon_at(pose, footprint)
        assert np.all(points >= [0, 0]) and np.all(points <= [2.7, 1.0])
        assert grid.pose_is_free(pose, footprint, padding=.015)
        for other in starts[index+1:]:
            assert not polygons_overlap(polygon_at(pose, footprint), polygon_at(other, footprint), clearance=.08)
    assert list(load_mission_config(PACKAGE / 'config/mission.yaml', ARENA, num_robots=1)['robots']) == ['robot1']
    for target in config['targets'].values():
        slots = target_slots(target)
        assert len(slots) == (2 if target['type'] == 'cooperative_rescue' else 1)
        for pose in staging_poses(target, grid, footprint, margin=.3):
            assert np.hypot(pose[0]-target['center'][0], pose[1]-target['center'][1]) >= target['radius']+.29
            assert grid.pose_is_free(Pose2D(*pose), footprint, padding=.03)


def test_standard_cooperative_staging_lanes_allow_straight_entry(tmp_path):
    from edgeai_rescue.geometry import staging_poses, target_slots
    from edgeai_rescue.launch_support import GLOBAL_FOOTPRINT_PADDING
    data, metadata = generate(ARENA/'worlds/rescue_arena.sdf', ARENA/'models', tmp_path/'map')
    grid = OccupancyGrid(data, metadata['resolution'], metadata['origin'])
    _, body = describe_robot(ARENA/'urdf/edgeai_robot_real.urdf.xacro', 'robot1')
    target = load_mission_config(PACKAGE/'config/mission.yaml', ARENA)['targets']['C1']
    staging = staging_poses(target, grid, body, padding=GLOBAL_FOOTPRINT_PADDING)
    for start, goal in zip(staging, target_slots(target)):
        delta = np.asarray(goal[:2]) - start[:2]
        np.testing.assert_allclose(delta/np.linalg.norm(delta), [np.cos(goal[2]), np.sin(goal[2])], atol=1e-8)
        for xy in np.linspace(start[:2], goal[:2], 12):
            assert grid.pose_is_free(Pose2D(*xy, goal[2]), body, padding=GLOBAL_FOOTPRINT_PADDING)


def test_rviz_shows_every_launched_robot_and_its_path(tmp_path):
    from edgeai_rescue.launch_support import fleet_rviz
    for count in (1, 2, 3, 4):
        names = [f'robot{i+1}' for i in range(count)]
        output = tmp_path / 'fleet.rviz'
        fleet_rviz(PACKAGE / 'rviz/rescue_part2.rviz', output, names)
        displays = yaml.safe_load(output.read_text())['Visualization Manager']['Displays']
        models = [d for d in displays if d['Class'].endswith('/RobotModel') and d['Enabled']]
        assert [d['TF Prefix'] for d in models] == names
        assert [d['Description Topic']['Value'] for d in models] == [f'/{n}/robot_description' for n in names]
        assert [d['Topic']['Value'] for d in displays if d['Class'].endswith('/Path') and d['Enabled']] == [
            f'/{n}/plan' for n in names]
        assert not any(d['Enabled'] for d in displays if d['Class'].endswith('/LaserScan'))


def test_smac_analytic_heading_stays_inside_footprint_bins():
    config = yaml.safe_load((PACKAGE / 'config/nav2.yaml').read_text())
    bins = config['planner_server']['ros__parameters']['GridBased']['angle_quantization_bins']
    # Match Jazzy Smac's float bin size, double heading, then float bin coordinate.
    # The upper endpoint bounds every heading the analytic shortcut can generate.
    bin_size = np.float32(2.) * np.float32(math.pi) / np.float32(bins)
    assert np.float32(math.tau / float(bin_size)) < bins


def test_nav2_padding_encloses_the_stop_zone_and_accepts_the_recorded_passage_pose(tmp_path):
    import ast
    from edgeai_rescue.launch_support import robot_parameters
    from edgeai_rescue.robot_model import drive_center_x
    model = ARENA / 'urdf/edgeai_robot_real.urdf.xacro'
    _, body = describe_robot(model, 'robot1')
    mission = load_mission_config(PACKAGE/'config/mission.yaml', ARENA)
    start = mission['robots']['robot1']
    config = yaml.safe_load((PACKAGE/'config/nav2.yaml').read_text())
    params = robot_parameters(config, 'robot1', start, body, drive_center_x(model), mission)['robot1']
    local = params['local_costmap']['local_costmap']['ros__parameters']
    global_map = params['global_costmap']['global_costmap']['ros__parameters']
    assert global_map['footprint'] == local['footprint']
    assert global_map['footprint_padding'] == mission['navigation']['global_footprint_padding']
    assert local['footprint_padding'] == mission['navigation']['local_footprint_padding']
    assert global_map['footprint_padding'] >= local['footprint_padding']
    footprint = polygon_at(Pose2D(0., 0., 0.), ast.literal_eval(local['footprint']), local['footprint_padding'])
    stop = np.asarray(ast.literal_eval(params['collision_monitor']['ros__parameters']['StopFootprint']['points']))
    assert np.all(np.abs(footprint) >= np.abs(stop))
    data, meta = generate(ARENA/'worlds/rescue_arena.sdf', ARENA/'models', tmp_path/'passage')
    grid = OccupancyGrid(data, meta['resolution'], meta['origin'])
    for x in np.linspace(1.656, 2.45, 33):
        for heading in (.055, math.pi/32):
            assert grid.pose_is_free(Pose2D(x, 2.785, heading), body, global_map['footprint_padding'])
    assert not grid.pose_is_free(Pose2D(1.656, 2.93, .055), body, global_map['footprint_padding'])

@pytest.mark.parametrize('local,global_pad', [(.02,.05), (.06,.05), (.04,float('inf'))])
def test_nav2_padding_rejects_an_undersized_or_nonfinite_envelope(local, global_pad):
    from edgeai_rescue.launch_support import footprint_paddings
    with pytest.raises(ValueError):
        footprint_paddings({'navigation': {'local_footprint_padding': local, 'global_footprint_padding': global_pad}})
