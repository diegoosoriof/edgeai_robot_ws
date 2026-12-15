"""Verify the parked robot pose report with local ROS messages only."""

import json
from types import SimpleNamespace

from builtin_interfaces.msg import Time

from edgeai_aruco.parked_pose import ParkedPoseReporter

from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped

from nav_msgs.msg import Odometry

import pytest

from tf2_ros import TransformException


NOW = 100_000_000_000


def stamp(offset_ns=0):
    """Construct a timestamp relative to the test's ROS clock."""
    sec, nanosec = divmod(NOW + offset_ns, 1_000_000_000)
    return Time(sec=sec, nanosec=nanosec)


def odom(offset_ns=0, linear=0., angular=0.):
    """Make one driver sample."""
    message = Odometry()
    message.header.stamp = stamp(offset_ns)
    message.twist.twist.linear.x = linear
    message.twist.twist.angular.z = angular
    return message


@pytest.fixture
def observer(tmp_path):
    """Provide an isolated robot and valid measurements without starting a ROS graph."""
    node = ParkedPoseReporter.__new__(ParkedPoseReporter)
    node.robot_id = 'robot2'
    node.run_id = '20261212T181313Z_cae08c9c'
    node.map_revision = '1c' * 32
    node.base_frame = 'base_link'
    node.started_ns = NOW - 15_000_000_000
    node.odom_ns = node.stationary_since = None
    node.report_file = tmp_path / 'report.json'
    node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=NOW))
    node.amcl, node.match = PoseWithCovarianceStamped(), PoseWithCovarianceStamped()
    for msg in (node.amcl, node.match):
        msg.header.stamp = stamp(-100_000_000)
        msg.header.frame_id = 'map'
        msg.pose.pose.position.x = 2.
        msg.pose.pose.position.y = -1.
        msg.pose.pose.orientation.w = 1.
    tf = TransformStamped()
    tf.header.stamp = stamp(-20_000_000)
    tf.transform.translation.x = 2.
    tf.transform.translation.y = -1.
    tf.transform.rotation.w = 1.

    def lookup(parent, child, time):
        assert (parent, child, time.nanoseconds) == ('map', 'base_link', 0)
        return tf

    node.buffer = SimpleNamespace(lookup_transform=lookup, transform=tf)
    node.on_odometry(odom(-300_000_000))
    node.on_odometry(odom())
    return node


@pytest.mark.parametrize('robot', ['robot2', 'robot3', 'robot4'])
def test_pose_report_identifies_robot_run_map_and_observation_time(observer, robot):
    """The report contains map coordinates and retains the actual TF observation time."""
    observer.robot_id = robot
    observer.write_report()
    assert json.loads(observer.report_file.read_text()) == {
        'robot_id': robot, 'run_id': observer.run_id, 'map_revision': observer.map_revision,
        'frame_id': 'map', 'status': 'localized', 'x': 2., 'y': -1., 'yaw': 0.,
        'reported_ns': NOW, 'stamp_ns': NOW - 20_000_000, 'stationary': True,
    }


@pytest.mark.parametrize('fault', [
    'no_amcl', 'old_amcl', 'wrong_frame', 'future_match', 'old_match', 'previous_run',
    'disagreement', 'xy_covariance', 'yaw_covariance', 'stale_tf', 'invalid_tf', 'missing_tf',
])
def test_discard_pose_when_evidence_is_incomplete(observer, fault):
    """Never retain the last coordinates when the evidence expires or disagrees."""
    node = observer
    node.write_report()
    if fault == 'no_amcl':
        node.amcl = None
    elif fault == 'old_amcl':
        node.amcl.header.stamp = stamp(-2_500_000_001)
    elif fault == 'wrong_frame':
        node.match.header.frame_id = 'odom'
    elif fault == 'future_match':
        node.match.header.stamp = stamp(1)
    elif fault == 'old_match':
        node.match.header.stamp = stamp(-12_000_000_001)
    elif fault == 'previous_run':
        node.started_ns = NOW - 500_000_000
        node.match.header.stamp = stamp(-1_000_000_000)
    elif fault == 'disagreement':
        node.match.pose.pose.position.x += .13
    elif fault == 'xy_covariance':
        node.amcl.pose.covariance[0] = .021
    elif fault == 'yaw_covariance':
        node.amcl.pose.covariance[35] = .11
    elif fault == 'stale_tf':
        node.buffer.transform.header.stamp = stamp(-500_000_001)
    elif fault == 'invalid_tf':
        node.buffer.transform.transform.translation.y = float('nan')
    elif fault == 'missing_tf':
        def missing_transform(*_args):
            raise TransformException('Disconnected TF tree')
        node.buffer.lookup_transform = missing_transform
    with node.report_file.open() as previous:
        node.write_report()
        assert json.load(previous)['status'] == 'localized'
    report = json.loads(node.report_file.read_text())
    assert report['status'] == 'unlocalized' and report['stationary']
    assert report['stamp_ns'] == NOW
    assert report['x'] is report['y'] is report['yaw'] is None


@pytest.mark.parametrize('linear,angular', [(.011, 0.), (0., -.021)])
def test_motion_requires_new_stationary_measurements(observer, linear, angular):
    """The reporter needs measured stillness over 300 ms before reporting a pose."""
    observer.on_odometry(odom(linear=linear, angular=angular))
    assert not observer.report(NOW)['stationary']
    observer.on_odometry(odom(10_000_000))
    assert not observer.report(NOW + 310_000_000)['stationary']
    observer.on_odometry(odom(310_000_000))
    assert observer.report(NOW + 310_000_000)['status'] == 'localized'


def test_disconnected_odometry_expires_and_resets_standstill(observer):
    """Loss of the driver cancels the last observation and interrupts the hold."""
    report = observer.report(NOW + 500_000_001)
    assert report['status'] == 'unavailable' and not report['stationary']
    assert report['x'] is report['y'] is report['yaw'] is report['stamp_ns'] is None
    observer.on_odometry(odom(600_000_000))
    assert not observer.report(NOW + 600_000_000)['stationary']
