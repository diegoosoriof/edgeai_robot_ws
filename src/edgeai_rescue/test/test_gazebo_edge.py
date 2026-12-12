"""Exercise the Gazebo adapter's observation and goal contract without a ROS graph."""

import json
from pathlib import Path
from types import SimpleNamespace

import yaml

from edgeai_rescue.edge_coordinator import BackupGoal, NavigationGoal, NavigationStatus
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
