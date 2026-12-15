"""Report a stationary robot's verified pose on the received map."""

import json
import math
import re
from pathlib import Path
from tempfile import NamedTemporaryFile

from geometry_msgs.msg import PoseWithCovarianceStamped

from nav_msgs.msg import Odometry

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time

from tf2_ros import Buffer, TransformException, TransformListener

from .part1_hardware import ROBOTS
from .registry import stamp_ns
from .scan_initializer import nearby, yaw


def valid_parked_estimate(amcl, match, map_frame, now):
    """Check AMCL and scan match frame, age in ROS nanoseconds and AMCL uncertainty."""
    for observation, age_limit in ((amcl, 2_500_000_000), (match, 12_000_000_000)):
        if observation is None or observation.header.frame_id != map_frame:
            return False
        stamp = stamp_ns(observation.header.stamp)
        if stamp <= 0 or not 0 <= now - stamp <= age_limit:
            return False
    cov = amcl.pose.covariance
    xy_variance = (cov[0] + cov[7]) / 2 + math.hypot((cov[0] - cov[7]) / 2, cov[1])
    return 0 <= xy_variance <= .02 and 0 <= cov[35] <= .10


class ParkedPoseReporter(Node):
    """Read local measurements and replace the upload worker's JSON report once a second."""

    def __init__(self):
        """Bind this process to one robot and one verified map revision."""
        super().__init__('parked_pose')
        self.robot_id = self.declare_parameter('robot_id', '').value
        self.run_id = self.declare_parameter('run_id', '').value
        self.map_revision = self.declare_parameter('map_revision', '').value
        self.base_frame = self.declare_parameter('base_frame', '').value
        odom_topic = self.declare_parameter('odom_topic', '/odom').value
        report_file = self.declare_parameter('report_file', '').value
        if self.robot_id not in ROBOTS or self.robot_id == 'robot1':
            raise ValueError('Only parked robots may report a pose')
        if not re.fullmatch(r'[0-9]{8}T[0-9]{6}Z_[0-9a-f]{8}', self.run_id):
            raise ValueError('Invalid Part 1 run ID')
        if not re.fullmatch(r'[0-9a-f]{64}', self.map_revision):
            raise ValueError('Invalid map revision')
        if not self.base_frame or self.base_frame == 'map' or self.base_frame.startswith('/') or not report_file:
            raise ValueError('Set the measured base_frame and a report_file')
        self.report_file = Path(report_file).expanduser()
        self.report_file.parent.mkdir(parents=True, exist_ok=True)
        self.started_ns = self.get_clock().now().nanoseconds
        self.odom_ns = self.stationary_since = self.amcl = self.match = None
        self.buffer = Buffer(node=self)
        self.listener = TransformListener(self.buffer, self)
        self.create_subscription(Odometry, odom_topic, self.on_odometry, qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, 'amcl_pose',
                                 lambda msg: setattr(self, 'amcl', msg), qos_profile_sensor_data)
        latch = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(PoseWithCovarianceStamped, 'scan_match',
                                 lambda msg: setattr(self, 'match', msg), latch)
        self.write_report()
        self.create_timer(1., self.write_report)

    def on_odometry(self, message):
        """Require consecutive still measurements and reset on motion or interrupted odometry."""
        stamp = stamp_ns(message.header.stamp)
        twist = message.twist.twist
        if not (math.hypot(twist.linear.x, twist.linear.y) <= .01 and abs(twist.angular.z) <= .02):
            self.stationary_since = None
        elif self.stationary_since is None or not 0 <= stamp - self.odom_ns <= 500_000_000:
            self.stationary_since = stamp
        self.odom_ns = stamp

    def report(self, now):
        """Return coordinates only while standstill, TF and scan matching agree."""
        result = {
            'robot_id': self.robot_id, 'run_id': self.run_id, 'map_revision': self.map_revision,
            'frame_id': 'map', 'reported_ns': now, 'stamp_ns': None, 'status': 'unavailable',
            'stationary': False, 'x': None, 'y': None, 'yaw': None,
        }
        if self.odom_ns is None or self.odom_ns < self.started_ns or not 0 <= now - self.odom_ns <= 500_000_000:
            return result
        result.update(status='unlocalized', stamp_ns=self.odom_ns)
        if self.stationary_since is None or self.odom_ns - self.stationary_since < 300_000_000:
            return result
        result['stationary'] = True
        if not valid_parked_estimate(self.amcl, self.match, 'map', now):
            return result
        # A transient-local match from a previous launch must not confirm this map.
        if min(stamp_ns(self.amcl.header.stamp), stamp_ns(self.match.header.stamp)) < self.started_ns:
            return result
        try:
            transform = self.buffer.lookup_transform('map', self.base_frame, Time())
        except TransformException:
            return result
        stamp = stamp_ns(transform.header.stamp)
        point = transform.transform.translation
        pose = (point.x, point.y, yaw(transform.transform.rotation))
        if stamp < self.started_ns or not 0 <= now - stamp <= 500_000_000 or not all(map(math.isfinite, pose)):
            return result
        match = self.match.pose.pose
        if nearby(pose, (match.position.x, match.position.y, yaw(match.orientation))):
            result.update(status='localized', stamp_ns=stamp, x=pose[0], y=pose[1], yaw=pose[2])
        return result

    def write_report(self):
        """Atomically replace the local report, including on loss of localization."""
        content = json.dumps(self.report(self.get_clock().now().nanoseconds), allow_nan=False)
        with NamedTemporaryFile('w', dir=self.report_file.parent, delete=False) as stream:
            stream.write(content + '\n')
        Path(stream.name).replace(self.report_file)


def main(args=None):
    """Run the read-only ROS observer."""
    rclpy.init(args=args)
    node = ParkedPoseReporter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
