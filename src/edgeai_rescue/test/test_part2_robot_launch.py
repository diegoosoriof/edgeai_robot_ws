"""Test hardware launch wiring locally without running drivers or starting SSH."""

import runpy
import xml.etree.ElementTree as ET
from hashlib import sha256
from pathlib import Path
from types import SimpleNamespace

from edgeai_aruco.stage1_export import export_stage1

import pytest

import yaml


SRC = Path(__file__).resolve().parents[2]
LAUNCH = SRC / 'edgeai_rescue/launch/part2_robot.launch.py'
RUN = '20261212T181313Z_cae08c9c'


@pytest.fixture
def launch():
    """Load each launch in isolation from the installed package tree."""
    return runpy.run_path(str(LAUNCH))


@pytest.fixture
def hardware(tmp_path):
    """Use a real exported four-row submission and nondefault driver names."""
    root = tmp_path / RUN
    root.mkdir()
    origin = SimpleNamespace(orientation=SimpleNamespace(x=0., y=0., z=0., w=1.),
                             position=SimpleNamespace(x=0., y=0.))
    grid = SimpleNamespace(header=SimpleNamespace(frame_id='map'), data=[0] * 3600,
                           info=SimpleNamespace(width=60, height=60, resolution=.1, origin=origin))
    robots = [{'robot_id': f'robot{i}', 'x': i, 'y': i, 'yaw': .1, 'stamp_s': 5., 'status': 'localized'}
              for i in range(1, 5)]
    submission = export_stage1(root / 'submission', grid, 5., [], robots)
    hashes = ''.join(f'{sha256(f.read_bytes()).hexdigest()}  {f.name}\n' for f in submission.iterdir())
    (root / 'frozen.sha256').write_text(hashes)
    path = submission / 'map.yaml'
    return {'robot_id': 'robot1', 'run_id': RUN, 'map_yaml': str(path), 'edge_ssh': 'team-edge',
            'map_revision': yaml.safe_load(path.read_text())['map_revision'],
            'odom_frame': 'wheel_odom', 'base_frame': 'robot_base', 'odom_topic': '/hardware/odom',
            'scan_topic': '/hardware/scan', 'cmd_vel_topic': '/hardware/cmd_vel'}


@pytest.mark.parametrize('robot,domain', [('robot1', '3'), ('robot2', '5'), ('robot3', '0'), ('robot4', '2')])
def test_robot_domain_and_submission_are_bound(launch, hardware, robot, domain):
    """Require the map revision and hardware domain that match this launch."""
    hardware['robot_id'] = robot
    launch['validate_hardware'](hardware, domain)
    with pytest.raises(ValueError, match='ROS_DOMAIN_ID'):
        launch['validate_hardware'](hardware, '8')


@pytest.mark.parametrize('key,value', [
    ('cmd_vel_topic', '/rescue/nav_cmd_vel'), ('cmd_vel_topic', '/rescue/smoothed_cmd_vel'),
    ('cmd_vel_topic', '/rescue/controller_cmd_vel'), ('odom_topic', '/rescue/nav_odom'),
    ('odom_topic', '/hardware/scan'), ('base_frame', 'wheel_odom'), ('odom_frame', '/odom'),
    ('base_frame', 'map'), ('map_revision', '0' * 64), ('map_yaml', 'map.yaml'),
    ('run_id', '20261212T181313Z_cae08c9d'),
])
def test_reject_mismatch_or_velocity_bypass(launch, hardware, key, value):
    """Never start a stack with inconsistent identity or aliased driver topics."""
    hardware[key] = value
    with pytest.raises(ValueError):
        launch['validate_hardware'](hardware, '3')


def test_recheck_frozen_pose_hash_before_starting(launch, hardware):
    """Editing a downloaded pose must fail even when the map revision matches."""
    path = Path(hardware['map_yaml']).with_name('robots.csv')
    path.write_bytes(path.read_bytes().replace(b'robot1,1,1,', b'robot1,3,2,'))
    with pytest.raises(ValueError, match='Checksum'):
        launch['validate_hardware'](hardware, '3')


def test_hardware_stack_uses_one_reservation_tree_and_gated_velocity(launch, hardware, monkeypatch):
    """Both the navigator and agent must use the same tree and hardware clock."""
    build = launch['launch_robot']
    monkeypatch.setitem(build.__globals__, 'get_package_share_directory', lambda name: str(SRC / name))
    monkeypatch.setitem(build.__globals__, 'Node', lambda **kwargs: kwargs)
    context = SimpleNamespace(launch_configurations=hardware, environment={'ROS_DOMAIN_ID': '3'})
    actions = build(context)
    nodes = {a['name']: a for a in actions if isinstance(a, dict)}
    managed = nodes['lifecycle_manager_navigation']['parameters'][-1]['node_names']
    assert set(managed) == set(nodes) - {'part2_agent', 'lifecycle_manager_navigation'}
    assert nodes['map_server']['parameters'][-1]['yaml_filename'] == hardware['map_yaml']
    assert all('on_exit' in node for node in nodes.values())
    assert nodes['controller_server']['remappings'] == [('cmd_vel', launch['RAW'])]
    assert nodes['behavior_server']['remappings'] == [('cmd_vel', launch['RAW'])]
    assert nodes['velocity_smoother']['remappings'] == [
        ('cmd_vel', launch['RAW']), ('cmd_vel_smoothed', launch['SMOOTH'])]
    nav = Path(nodes['controller_server']['parameters'][0])
    settings = yaml.safe_load(nav.read_text())
    params = {name: section.get(name, section)['ros__parameters'] for name, section in settings.items()}
    assert all(not p['use_sim_time'] for p in params.values())
    assert 'robot1/' not in nav.read_text()
    assert hardware['cmd_vel_topic'] not in nav.read_text()
    assert all(params[k]['odom_topic'] == '/rescue/nav_odom'
               for k in ('controller_server', 'velocity_smoother', 'bt_navigator'))
    assert params['amcl']['scan_topic'] == '/hardware/scan'
    assert params['amcl']['base_frame_id'] == 'robot_base'
    assert params['amcl']['odom_frame_id'] == 'wheel_odom'
    assert not params['amcl']['set_initial_pose']  # Agent supplies SetInitialPose with uncertainty.
    assert params['local_costmap']['voxel_layer']['scan']['topic'] == '/hardware/scan'
    assert params['global_costmap']['obstacle_layer']['scan']['topic'] == '/hardware/scan'
    assert params['global_costmap']['footprint'] == params['local_costmap']['footprint']
    follow = params['controller_server']['FollowPath']
    inflation = params['local_costmap']['inflation_layer']
    assert inflation['inflation_radius'] >= follow['cost_scaling_dist'] > .3
    assert inflation['cost_scaling_factor'] == follow['inflation_cost_scaling_factor']
    assert params['global_costmap']['inflation_layer']['inflation_radius'] == .4
    assert params['global_costmap']['static_layer']['footprint_clearing_enabled']
    assert params['global_costmap']['always_send_full_costmap']
    assert params['behavior_server']['behavior_plugins'] == ['wait']
    bt = params['bt_navigator']
    assert bt['navigators'] == ['navigate_to_pose']
    assert 'edgeai_traffic_bt' in bt['plugin_lib_names']
    tree = bt['default_nav_to_pose_bt_xml']
    assert tree == nodes['part2_agent']['parameters'][-1]['bt_xml']
    xml = ET.parse(tree)
    assert xml.findall('.//FollowPath') == xml.findall('.//ReservedNavigation//FollowPath')
    assert {node.get('controller_id') for node in xml.findall('.//FollowPath')} == {'FollowPath', 'ClearanceFollowPath'}
    assert not params['planner_server']['GridBased']['allow_unknown']
    assert params['controller_server']['general_goal_checker']['xy_goal_tolerance'] <= .05
    assert params['velocity_smoother']['max_velocity'] == [.2, 0., .6]
    assert params['velocity_smoother']['min_velocity'] == [-.15, 0., -.6]
    collision = params['collision_monitor']
    assert collision['cmd_vel_in_topic'] == launch['SMOOTH']
    assert collision['cmd_vel_out_topic'] == '/rescue/nav_cmd_vel'
    assert not collision['enable_stamped_cmd_vel']
    assert collision['scan']['topic'] == hardware['scan_topic'] and collision['scan']['enabled']
