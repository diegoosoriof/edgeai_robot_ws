"""Initialize AMCL from a shared occupancy grid and two consistent laser scans."""

from concurrent.futures import ThreadPoolExecutor
import math

from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.srv import SetInitialPose
from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Empty
from tf2_ros import Buffer, TransformException, TransformListener

from .global_scan import ScanMap, rotation


def yaw(quaternion):
    return math.atan2(2 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y),
                      1 - 2 * (quaternion.y ** 2 + quaternion.z ** 2))


def nearby(first, second):
    return (math.hypot(first[0] - second[0], first[1] - second[1]) <= .12 and
            abs(math.remainder(first[2] - second[2], math.tau)) <= .16)


class ScanInitializer(Node):
    def __init__(self):
        super().__init__('scan_initializer')
        self.base_frame = self.declare_parameter('base_frame', 'base_footprint').value
        self.map_frame = self.declare_parameter('map_frame', 'map').value
        map_topic = self.declare_parameter('map_topic', '/map').value
        scan_topic = self.declare_parameter('scan_topic', 'scan').value
        self.min_known_area = self.declare_parameter('min_known_area', 0.).value
        self.min_support = self.declare_parameter('min_support', .60).value
        self.recheck_period = self.declare_parameter('recheck_period', 0.).value
        self.mapped_robots = self.declare_parameter('mapped_robots', False).value
        self.grid = self.scan = self.last_scan = self.estimate = None
        self.work = self.request = None
        self.initialized = False
        self.next_check_ns = 0
        self.amcl = None
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.buffer = Buffer(node=self)
        self.listener = TransformListener(self.buffer, self)
        self.seed = self.create_client(SetInitialPose, 'set_initial_pose')
        latch = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.matches = self.create_publisher(PoseWithCovarianceStamped, 'scan_match', latch)
        self.create_subscription(OccupancyGrid, map_topic, self.on_map,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(LaserScan, scan_topic, lambda msg: setattr(self, 'scan', msg),
                                 qos_profile_sensor_data)
        if self.recheck_period:
            self.nomotion = self.create_client(Empty, 'request_nomotion_update')
            self.pending_nomotion = None
            self.create_subscription(PoseWithCovarianceStamped, 'amcl_pose',
                                     lambda msg: setattr(self, 'amcl', msg), qos_profile_sensor_data)
            self.create_timer(.8, self.update_stationary_pose)
        self.timer = self.create_timer(.25, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_map(self, grid):
        if grid.header.frame_id == self.map_frame and grid.info.resolution > 0:
            if self.grid is None and self.min_known_area:
                area = np.count_nonzero(np.asarray(grid.data) >= 0) * grid.info.resolution ** 2
                if area < self.min_known_area:
                    self.get_logger().warning(
                        f'Map has {area:.2f} m² known, scan matching requires {self.min_known_area:.2f} m². '
                        'For a smaller practice map, check min_localization_area.')
            self.grid = grid

    def update_stationary_pose(self):
        if (self.initialized and self.nomotion.service_is_ready()
                and (self.pending_nomotion is None or self.pending_nomotion.done())):
            self.pending_nomotion = self.nomotion.call_async(Empty.Request())

    def snapshot(self):
        scan = self.scan
        stamp = Time.from_msg(scan.header.stamp)
        age = self.get_clock().now().nanoseconds - stamp.nanoseconds
        if stamp == self.last_scan or stamp.nanoseconds <= 0 or not 0 <= age < 1_000_000_000:
            return None
        try:
            transform = self.buffer.lookup_transform(self.base_frame, scan.header.frame_id, stamp).transform
        except TransformException:
            return None
        self.last_scan = stamp
        stride = max(1, len(scan.ranges) // 88)
        ranges = np.asarray(scan.ranges)[::stride]
        angles = scan.angle_min + np.arange(len(ranges)) * stride * scan.angle_increment
        hits = (ranges >= max(.15, scan.range_min)) & (ranges < scan.range_max - .05)
        vectors = np.column_stack((ranges[hits] * np.cos(angles[hits]), ranges[hits] * np.sin(angles[hits])))
        origin = np.array([transform.translation.x, transform.translation.y])
        return scan.header.stamp, vectors @ rotation(yaw(transform.rotation)) + origin, origin

    def estimate_pose(self, grid, hits, origin):
        info = grid.info
        cells = np.asarray(grid.data).reshape(info.height, info.width)
        if np.count_nonzero(cells >= 0) * info.resolution ** 2 < self.min_known_area:
            return None
        estimate = ScanMap(cells, info.resolution, mapped_robots=self.mapped_robots).locate(
            hits, origin, self.min_support)
        if estimate is None:
            return None
        angle = yaw(info.origin.orientation)
        x, y = np.array(estimate[:2]) @ rotation(angle)
        return x + info.origin.position.x, y + info.origin.position.y, math.remainder(estimate[2] + angle, math.tau)

    def tick(self):
        now = self.get_clock().now().nanoseconds
        if (self.grid is None or self.scan is None or not self.seed.service_is_ready()
                or (self.initialized and (not self.recheck_period or now < self.next_check_ns))):
            return
        if self.request is not None:
            if not self.request.done():
                return
            self.initialized = self.request.exception() is None
            self.request = None
            if self.initialized:
                self.get_logger().info('AMCL pose set from two consistent scan-to-map matches')
                self.confirm_match(self.estimate)
                return
            self.estimate = None
        if self.work is not None:
            if not self.work.done():
                return
            try:
                estimate = self.work.result()
            except (ValueError, RuntimeError) as error:
                self.get_logger().warning(f'Global scan match failed: {error}', throttle_duration_sec=5.)
                estimate = None
            self.work = None
            previous, self.estimate = self.estimate, estimate
            if previous is not None and estimate is not None and nearby(previous, estimate):
                if self.amcl_agrees(estimate, now):
                    self.confirm_match(estimate)
                else:
                    self.request = self.seed.call_async(SetInitialPose.Request(pose=self.pose_message(estimate)))
                return
        snapshot = self.snapshot()
        if snapshot is not None:
            self.stamp, hits, origin = snapshot
            self.work = self.pool.submit(self.estimate_pose, self.grid, hits, origin)

    def amcl_agrees(self, estimate, now):
        if self.amcl is None or self.amcl.header.frame_id != self.map_frame:
            return False
        if not 0 <= now - Time.from_msg(self.amcl.header.stamp).nanoseconds <= 2_500_000_000:
            return False
        pose = self.amcl.pose.pose
        return nearby(estimate, (pose.position.x, pose.position.y, yaw(pose.orientation)))

    def pose_message(self, estimate):
        message = PoseWithCovarianceStamped()
        message.header.frame_id = self.map_frame
        message.header.stamp = self.stamp
        x, y, angle = estimate
        pose = message.pose.pose
        pose.position.x, pose.position.y = float(x), float(y)
        pose.orientation.z, pose.orientation.w = math.sin(angle / 2), math.cos(angle / 2)
        message.pose.covariance[0] = message.pose.covariance[7] = .0064
        message.pose.covariance[35] = .01
        return message

    def confirm_match(self, estimate):
        self.initialized = True
        self.matches.publish(self.pose_message(estimate))
        self.estimate = None
        self.next_check_ns = self.get_clock().now().nanoseconds + int(self.recheck_period * 1e9)


def main(args=None):
    rclpy.init(args=args)
    node = ScanInitializer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.pool.shutdown(cancel_futures=True)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
