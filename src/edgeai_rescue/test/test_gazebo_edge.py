"""Exercise the Gazebo adapter's observation and goal contract without a ROS graph."""

import importlib.util
import json
from pathlib import Path
from types import SimpleNamespace

from launch import LaunchContext
import pytest
import yaml

from edgeai_rescue.edge_coordinator import BackupGoal, NavigationGoal, NavigationStatus
from edgeai_rescue.edge_fleet import load_profile
from edgeai_rescue.gazebo_edge import GazeboEdgeNode, GazeboRobotAdapter
from edgeai_rescue.geometry import Pose2D
from edgeai_rescue.launch_support import robot_parameters
from edgeai_rescue.navigation import Job


class ActionRecorder:
    def __init__(self):
        self.jobs, self.canceled, self.feedback = [], [], []

    def ready(self):
        return True

    def navigate_pose(self, robot, pose, feedback_callback):
        self.jobs.append(Job())
        self.feedback.append(feedback_callback)
        return self.jobs[-1]

    def cancel(self, robot):
        self.canceled.append(robot)
        self.jobs[-1].cancel_requested = True


def verifier_message(stamp):
    data = {'time': stamp, 'map_frame': 'map', 'localized': {'robot1': True},
            'poses': {'robot1': {'x': 1.2, 'y': 3.4, 'yaw': .5, 'tf_stamp': 1.8,
                                 'pose_stamp': 1.7, 'scan_stamp': 1.9,
                                 'xy_variance': .001, 'yaw_variance': .002}}}
    return SimpleNamespace(data=json.dumps(data))


def test_adapter_uses_source_timestamps_and_rejects_replayed_samples():
    adapter = GazeboRobotAdapter('robot1', 'map', ActionRecorder(), lambda *args, **kwargs: None)
    adapter.update_verification(verifier_message(2.))
    assert adapter.observe(1.9) == {}
    adapter.update_verification(verifier_message(1.5))
    observation = adapter.observe(2.1)['robot1']
    assert observation.stamp == 2.
    assert observation.estimate.pose == Pose2D(1.2, 3.4, .5)
    assert observation.estimate.pose_stamp == 1.7
    assert observation.estimate.scan_stamp == 1.9
    assert observation.localized and observation.available


def test_replacement_waits_for_cancellation_and_ignores_old_feedback():
    navigation = ActionRecorder()
    events = []
    adapter = GazeboRobotAdapter('robot1', 'map', navigation, lambda event, **values: events.append((event, values)))
    adapter.update_verification(verifier_message(2.))
    first = NavigationGoal(1, 'robot1', 'map', Pose2D(1., 2.), 'first')
    second = NavigationGoal(2, 'robot1', 'map', Pose2D(3., 4.), 'second')
    adapter.dispatch(first)
    adapter.advance(False)
    assert not navigation.jobs
    adapter.advance(True)
    old_job, = navigation.jobs
    old_job.status = 'ACTIVE'
    assert adapter.can_move
    assert adapter.observe(2.1)['robot1'].navigation.status == NavigationStatus.ACTIVE

    adapter.cancel(first)
    adapter.dispatch(second)
    adapter.advance(True)
    assert not adapter.can_move
    assert len(navigation.jobs) == 1
    assert adapter.observe(2.1)['robot1'].navigation.goal_id == 2
    old_job.status = 'CANCELED'
    adapter.advance(True)
    assert len(navigation.jobs) == 2
    navigation.feedback[0](SimpleNamespace(feedback=SimpleNamespace(distance_remaining=5.)))
    assert adapter.distance_remaining is None
    navigation.feedback[1](SimpleNamespace(feedback=SimpleNamespace(distance_remaining=1.)))
    assert adapter.distance_remaining == 1.
    adapter.stop('robot1')
    assert navigation.canceled == ['robot1', 'robot1']
    assert not adapter.can_move
    assert any(event == 'action_status' and data['goal_id'] == 1 and data['status'] == 'CANCELED'
               for event, data in events)


def test_departure_reuses_the_existing_backup_action_and_reports_its_result():
    job = Job()
    commands = []

    def backup(robot, distance):
        commands.append((robot, distance))
        return job

    adapter = GazeboRobotAdapter('robot1', 'map', SimpleNamespace(backup=backup, ready=lambda: True),
                                 lambda *args, **kwargs: None)
    adapter.update_verification(verifier_message(2.))
    adapter.dispatch(BackupGoal(7, 'robot1', 'map', .4))
    adapter.advance(True)
    assert commands == [('robot1', .4)]
    job.status = 'SUCCEEDED'
    assert adapter.observe(2.1)['robot1'].navigation.goal_id == 7
    assert adapter.observe(2.1)['robot1'].navigation.status == NavigationStatus.SUCCEEDED


def test_single_robot_keeps_lidar_collision_monitor_and_both_locks():
    config = Path(__file__).resolve().parents[1] / 'config/nav2.yaml'
    template = yaml.safe_load(config.read_text())
    start = {'x': .45, 'y': .45, 'yaw': 0.}
    footprint = [(-.23, -.17), (.2, -.17), (.2, .17), (-.23, .17)]
    default = robot_parameters(template, 'robot1', start, footprint, .08)['robot1']
    assert default['collision_monitor']['ros__parameters']['observation_sources'] == ['scan', 'peer']
    single = robot_parameters(template, 'robot1', start, footprint, .08, include_peers=False)['robot1']
    assert single['collision_monitor']['ros__parameters']['observation_sources'] == ['scan']
    assert set(single['twist_mux']['ros__parameters']['locks']) == {'mission', 'localization'}
    for area in ('local_costmap', 'global_costmap'):
        assert single[area][area]['ros__parameters']['obstacle_layer']['observation_sources'] == 'scan'


@pytest.mark.parametrize('count,profile,isolated', [
    (2, 'edge_fleet_local.yaml', False), (4, 'edge_fleet_four.yaml', False),
    (4, 'edge_fleet_isolated.yaml', True),
    (4, 'edge_fleet_http_sim.yaml', True),
])
def test_bridge_launch_matches_local_fleet_profile(tmp_path, monkeypatch, count, profile, isolated):
    pkg = Path(__file__).resolve().parents[1]
    arena = pkg.parent / 'edgeai_robot_description'
    spec = importlib.util.spec_from_file_location('rescue_part2', pkg/'launch/rescue_part2.launch.py')
    launch = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(launch)
    monkeypatch.setattr(launch, 'Node', lambda **kwargs: SimpleNamespace(**kwargs))
    monkeypatch.setattr(launch, 'get_package_share_directory', lambda _package: str(tmp_path))
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path/'ros'))
    context = LaunchContext()
    context.launch_configurations.update({
        'config_file': str(pkg/'config/mission.yaml'), 'mission_mode': 'edge_bridge', 'num_robots': str(count),
        'map_yaml': str(pkg/'maps/rescue_reference.yaml'), 'map_image': '', 'evidence_dir': str(tmp_path),
        'gz_args': '-r -s', 'bridge_host': '127.0.0.1', 'bridge_port': str(launch.DEFAULT_PORT),
        'enable_rviz': 'true', 'enable_traffic': 'auto',
        'fleet_profile': str(pkg/'config'/profile) if isolated else '',
        'organizer_odom_fixture_port': '',
    })

    actions = launch.launch_part2(context, pkg, arena)
    nodes = [action for action in actions if isinstance(action, SimpleNamespace)]
    bridges = [action.parameters[-1] for action in nodes if action.executable == 'gazebo_bridge']
    resolved_config, = tmp_path.glob('*/mission_config.yaml')
    config = yaml.safe_load(resolved_config.read_text())
    starts, fleet = load_profile(pkg/'config'/profile, config)
    assert starts == config['robots']
    assert {bridge['robot_name']: (bridge['bridge_host'], bridge['bridge_port']) for bridge in bridges} == fleet
    assert {bridge['telemetry_port'] for bridge in bridges} == {18872 if profile == 'edge_fleet_http_sim.yaml' else 0}
    assert sum(bridge['publish_fleet_progress'] for bridge in bridges) == 1
    assert {node.namespace for node in nodes if node.executable == 'collision_monitor'} == set(fleet)
    peer_nodes = [node for node in nodes if node.executable == 'peer_obstacles']
    if isolated:
        domain_ids = dict(zip(fleet, map(str, range(88, 92))))
        for node in nodes:
            if hasattr(node, 'namespace'):
                assert node.additional_env == {'ROS_DOMAIN_ID': domain_ids[node.namespace]}
        assert {node.parameters[-1]['robot_name']: node.additional_env['ROS_DOMAIN_ID']
                for node in peer_nodes} == domain_ids
        for name in ('map_server', 'clock_bridge'):
            assert {node.additional_env['ROS_DOMAIN_ID'] for node in nodes
                    if getattr(node, 'name', None) == name} == set(domain_ids.values())
        monitor, = [node for node in nodes if node.executable == 'simulation_monitor']
        assert monitor.parameters[-1]['robot_domains'] == [88, 89, 90, 91]
        assert monitor.additional_env == {'ROS_DOMAIN_ID': '88'}
    else:
        assert len(peer_nodes) == 1

    rviz, = [node for node in nodes if node.executable == 'rviz2']
    displays = yaml.safe_load(Path(rviz.arguments[1]).read_text())['Visualization Manager']['Displays']
    visible = ['robot1'] if isolated else list(fleet)
    assert {display['TF Prefix']: display['Description Topic']['Value']
            for display in displays if display['Class'] == 'rviz_default_plugins/RobotModel'} == {
                robot: f'/{robot}/robot_description' for robot in visible}
    topics = {display['Topic']['Value'] for display in displays if 'Topic' in display}
    assert {'/map', '/rescue/markers', '/rescue/goals'} <= topics
    assert {f'/{robot}/plan' for robot in visible} <= topics


def test_operator_stop_before_map_prevents_autostart(monkeypatch):
    stop_reasons, locks = [], []
    node = SimpleNamespace(coordinator=None, robot='robot2', stop_before_map=None,
                           adapter=SimpleNamespace(stop=lambda robot: None), publish_lock=locks.append,
                           config={'map_frame': 'map'}, footprint=[])
    monkeypatch.setattr('edgeai_rescue.gazebo_edge.EdgeCoordinator',
                        lambda *args: SimpleNamespace(stop=stop_reasons.append))
    GazeboEdgeNode.stop_mission(node, 'Stopped by operator')
    origin = SimpleNamespace(position=SimpleNamespace(x=0., y=0.),
                             orientation=SimpleNamespace(x=0., y=0., z=0., w=1.))
    message = SimpleNamespace(header=SimpleNamespace(frame_id='map'), data=[0],
                              info=SimpleNamespace(height=1, width=1, origin=origin, resolution=.05))
    GazeboEdgeNode.on_map(node, message)
    assert locks == [True]
    assert stop_reasons == ['Stopped by operator']
