"""Verify physical Part 1 assignments without contacting any robot."""

import runpy
import sys
from pathlib import Path
from types import SimpleNamespace

from edgeai_aruco.part1_hardware import EXPLORER, EXPLORER_DOMAIN, cmd_vel_gain

from geometry_msgs.msg import Twist

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable

import pytest

import yaml


LAUNCH = Path(__file__).resolve().parents[1] / 'launch' / 'part1.launch.py'
SRC = LAUNCH.parents[2]


def test_bundled_driver_matches_default_gain(monkeypatch):
    """Run the actual input callback with no ROS node, publisher or driver hardware."""
    monkeypatch.delenv('EDGEAI_CMD_VEL_GAIN', raising=False)
    monkeypatch.setitem(sys.modules, 'robp_interfaces.msg', SimpleNamespace(DutyCycles=None))
    path = LAUNCH.parents[1] / 'scripts' / 'velocity_adapter.py'
    adapter = runpy.run_path(str(path))['VelocityAdapter']
    state = SimpleNamespace(max_linear=.5, max_angular=1., clamp=adapter.clamp)
    command = Twist()
    command.linear.x, command.angular.z = .14 / cmd_vel_gain(), -.6 / cmd_vel_gain()
    adapter.command_cb(state, command)
    assert (state.v, state.w) == pytest.approx((.14, -.6))


@pytest.fixture
def hardware(monkeypatch):
    """Resolve the real launch defaults and arguments without starting processes."""
    monkeypatch.setenv('ROS_DOMAIN_ID', '0')
    monkeypatch.delenv('EDGEAI_SSH_CONTROL', raising=False)
    module = runpy.run_path(str(LAUNCH))
    launch = module['launch_part1']
    monkeypatch.setitem(launch.__globals__, 'get_package_share_directory', lambda name: str(SRC / name))
    for action in ('Node', 'LifecycleNode'):
        monkeypatch.setitem(launch.__globals__, action, lambda **kwargs: kwargs)
    context = LaunchContext()
    for action in module['generate_launch_description']().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    assert context.launch_configurations['edge_ssh'] == ''
    context.launch_configurations.update(mode='hardware', robot_count='1', edge_ssh='team@edge',
                                         odom_frame='odom', base_frame='base_link', camera_frame='rgb_optical')
    return launch, context


@pytest.mark.parametrize('gain', ['1', '10'])
def test_hardware_launch_delivers_ssh_target_and_driver_settings(hardware, monkeypatch, gain):
    """Keep automatic upload connected when the navigation profile changes."""
    launch, context = hardware
    monkeypatch.setenv('EDGEAI_CMD_VEL_GAIN', gain)
    actions = launch(context)
    nodes = {a['executable']: a for a in actions if isinstance(a, dict)}
    nav_file = Path(nodes['controller_server']['parameters'][0])
    try:
        for action in actions:
            if isinstance(action, SetEnvironmentVariable):
                action.execute(context)
        assert context.environment['ROS_DOMAIN_ID'] == '3'
        recorder = nodes['part1_recorder']['parameters'][-1]
        assert recorder['edge_ssh'].evaluate(context) == 'team@edge'
        assert recorder['robot_ids'] == ['robot1']
        settings = yaml.safe_load(nav_file.read_text())
        assert recorder['odom_topics'] == ['/odom']
        for node in ('controller_server', 'velocity_smoother', 'bt_navigator'):
            assert settings[node]['ros__parameters']['odom_topic'] == '/part1/nav_odom'
        local = settings['local_costmap']['local_costmap']['ros__parameters']
        half_width = min(abs(y) for _, y in yaml.safe_load(local['footprint']))
        assert local['inflation_layer']['inflation_radius'] >= half_width + local['footprint_padding']
        profile = settings['velocity_smoother']['ros__parameters']
        assert [x * float(gain) for x in profile['max_velocity']] == pytest.approx([.14, 0., .8])
        assert settings['collision_monitor']['ros__parameters']['FootprintApproach'][
            'time_before_collision'] == pytest.approx(1.44 * float(gain))
    finally:
        nav_file.unlink(missing_ok=True)


@pytest.mark.parametrize('overrides', [
    {'mode': 'simulation'}, {'robot_count': '4'}, {'edge_ssh': 'invalid target'},
])
def test_edge_upload_requires_a_single_hardware_explorer(hardware, overrides):
    launch, context = hardware
    context.launch_configurations.update(overrides)
    with pytest.raises(ValueError, match='edge_ssh'):
        launch(context)


def test_nav_odom_cannot_feed_itself(hardware):
    launch, context = hardware
    context.launch_configurations['odom_topic'] = '/part1/nav_odom'
    with pytest.raises(ValueError, match='distinct'):
        launch(context)


def test_dopey_is_explorer_even_with_simulation_domain_in_shell(tmp_path, monkeypatch):
    """Reserve Dopey's domain and keep Bashful available as robot3."""
    monkeypatch.setenv('ROS_DOMAIN_ID', '0')
    assert (EXPLORER, EXPLORER_DOMAIN) == ('Dopey', 3)
    hardware_fleet = runpy.run_path(str(LAUNCH))['hardware_fleet']
    assert hardware_fleet('', 1) == []
    path = tmp_path / 'fleet.yaml'
    parked = {name: {'odom_frame': 'odom', 'base_frame': 'base_link'}
              for name in ('robot2', 'robot3', 'robot4')}
    path.write_text(yaml.safe_dump(parked))
    assert {name: row['domain_id'] for name, row in hardware_fleet(path, 4)} == {
        'robot2': 5, 'robot3': 0, 'robot4': 2,
    }

    parked['robot3']['domain_id'] = 3
    path.write_text(yaml.safe_dump(parked))
    with pytest.raises(ValueError, match='robot3 needs a distinct ROS domain'):
        hardware_fleet(path, 4)
