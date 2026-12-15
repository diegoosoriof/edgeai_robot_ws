"""Record Part 1 evidence and freeze the shared map, targets and fleet state."""

from concurrent.futures import ThreadPoolExecutor
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import uuid

import cv2
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from std_msgs.msg import Bool, Empty, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import Detection3DArray
import yaml

from .node import camera_calibration
from .parked_pose import valid_parked_estimate
from .part1_hardware import NAV_ODOM
from .registry import stamp_ns
from .scan_initializer import nearby, yaw
from .stage1_export import export_stage1
from .stage1_upload import upload_snapshot, validate_ssh_target


class Part1Recorder(Node):
    def __init__(self):
        super().__init__('part1_recorder')
        self.declare_parameter('output_root', 'runs/part1')
        default = Path(get_package_share_directory('edgeai_aruco')) / 'config/stage1_targets.yaml'
        catalog = Path(self.declare_parameter('target_catalog', str(default)).value)
        self.targets = yaml.safe_load(catalog.read_text())['targets']
        self.robots = self.declare_parameter('robot_ids', ['robot1', 'robot2', 'robot3', 'robot4']).value
        if not self.robots or self.robots[0] != 'robot1' or len(set(self.robots)) != len(self.robots):
            raise ValueError('Provide a fleet with unique IDs, beginning with explorer robot1')
        self.use_sim_time = self.get_parameter('use_sim_time').value
        self.edge_ssh = self.declare_parameter('edge_ssh', '').value
        self.upload_pool = self.upload_job = self.edge_upload = None
        if self.edge_ssh:
            if self.use_sim_time or list(self.robots) != ['robot1']:
                raise ValueError('edge_ssh requires the single-robot hardware launch')
            validate_ssh_target(self.edge_ssh)
            self.upload_pool = ThreadPoolExecutor(max_workers=1)
            self.edge_upload = {'state': 'waiting'}
            self.create_subscription(Empty, '/part1/exploration_complete', self.on_complete, 1)
        self.map_frame = self.declare_parameter('map_frame', 'map').value
        self.base_frames = dict(zip(self.robots, self.declare_parameter(
            'base_frames', [f'{robot}/base_footprint' for robot in self.robots]).value, strict=True))
        self.odom_frames = dict(zip(self.robots, self.declare_parameter(
            'odom_frames', [f'{robot}/odom' for robot in self.robots]).value, strict=True))
        self.odom_topics = dict(zip(self.robots, self.declare_parameter(
            'odom_topics', [f'/{robot}/odom' for robot in self.robots]).value, strict=True))
        self.nav_odom = None
        if not self.use_sim_time:
            # Nav2 requests reliable odometry. The driver's sensor stream can be best effort.
            if self.resolve_topic_name(self.odom_topics['robot1']) == self.resolve_topic_name(NAV_ODOM):
                raise ValueError(f'The driver odometry topic must be distinct from {NAV_ODOM}')
            self.nav_odom = self.create_publisher(Odometry, NAV_ODOM, 1)
        self.scan_topics = dict(zip(self.robots, self.declare_parameter(
            'scan_topics', [f'/{robot}/scan' for robot in self.robots]).value, strict=True))
        self.camera_frame = self.declare_parameter('camera_frame', 'robot1/camera_optical_frame').value
        organizer_frame = self.declare_parameter('organizer_frame', '').value
        transform = self.declare_parameter('map_to_organizer', [0., 0., 0.]).value
        if len(transform) != 3 or not all(map(math.isfinite, transform)):
            raise ValueError('map_to_organizer must contain finite x, y and yaw values')
        self.organizer_transform = {'frame_id': organizer_frame, 'pose': list(transform)} if organizer_frame else None
        self.buffer = Buffer(node=self)
        self.listener = TransformListener(self.buffer, self)
        self.root = Path(self.get_parameter('output_root').value).expanduser().resolve()
        self.bridge = CvBridge()
        self.run_dir = None
        self.started_ns = None
        self.started_wall = None
        self.images = {}
        self.pending_images = set()
        self.saved_images = set()
        self.summary = {}
        self.count = 0
        self.grid = None
        self.map_targets, self.odometry, self.amcl, self.stationary_since = {}, {}, {}, {}
        self.target_distances = {}
        self.scan_matches = {}
        self.explorer_stopped = False
        self.stop_observed_ns = 0
        self.allow_incomplete = False
        self.finishing_ns = self.submission = None
        latch = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.enabled_pub = self.create_publisher(Bool, '/part1/run_enabled', latch)
        self.enabled_pub.publish(Bool(data=False))
        self.summary_pub = self.create_publisher(String, '/part1/summary', latch)
        self.target_pub = self.create_publisher(String, '/part1/target', 10)
        self.create_service(Trigger, '/part1/start', self.start)
        self.create_service(Trigger, '/part1/finish', self.finish)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latch)
        self.create_subscription(Bool, '/part1/explorer_stopped', self.on_explorer_stopped, latch)
        for robot in self.robots:
            self.create_subscription(
                Odometry, self.odom_topics[robot], lambda msg, robot=robot: self.on_odometry(robot, msg),
                qos_profile_sensor_data)
            self.create_subscription(
                Detection3DArray, f'/{robot}/aruco/known_markers',
                lambda msg, robot=robot: self.on_targets(robot, msg), latch)
            if robot != 'robot1':
                self.create_subscription(
                    PoseWithCovarianceStamped, f'/{robot}/amcl_pose',
                    lambda msg, robot=robot: self.amcl.update({robot: msg}), qos_profile_sensor_data)
                self.create_subscription(
                    PoseWithCovarianceStamped, f'/{robot}/scan_match',
                    lambda msg, robot=robot: self.scan_matches.update({robot: msg}), latch)
        self.create_subscription(Detection3DArray, '/robot1/aruco/detections', self.detect, 10)
        self.create_subscription(Image, '/robot1/aruco/debug_image', self.image,
                                 qos_profile_sensor_data)
        self.preflight_subs = []
        if not self.use_sim_time:
            self.scans = {}
            self.rgb = self.camera_info = None
            image_topic = self.declare_parameter('image_topic', '/realsense/color/image_raw').value
            info_topic = self.declare_parameter('camera_info_topic', '/realsense/color/camera_info').value
            self.cmd_vel_topic = self.declare_parameter('cmd_vel_topic', '/cmd_vel').value
            self.preflight_subs = [
                self.create_subscription(Image, image_topic, self.on_preflight_image, qos_profile_sensor_data),
                self.create_subscription(CameraInfo, info_topic, self.on_preflight_info, qos_profile_sensor_data),
                *(self.create_subscription(LaserScan, self.scan_topics[robot],
                                           lambda msg, robot=robot: self.scans.update({robot: msg.header}),
                                           qos_profile_sensor_data) for robot in self.robots),
            ]
            self.create_service(Trigger, '/part1/preflight', self.preflight)
        self.create_timer(2.0, self.write_summary)
        self.create_timer(.1, self.maybe_export)
        self.get_logger().info('Ready for /part1/start; no run data recorded yet')

    def on_preflight_image(self, message):
        self.rgb = (message.header, message.width, message.height)

    def on_preflight_info(self, message):
        self.camera_info = message

    def hardware_problems(self):
        now = self.get_clock().now().nanoseconds

        def fresh(header):
            return -100_000_000 <= now - stamp_ns(header.stamp) <= 1_000_000_000

        issues = []
        for robot in self.robots:
            odom = self.odometry.get(robot)
            scan = self.scans.get(robot)
            base, odom_frame = self.base_frames[robot], self.odom_frames[robot]
            if odom is None or not fresh(odom.header) or odom.header.frame_id != odom_frame:
                issues.append(f'{robot}: waiting for fresh {self.odom_topics[robot]} in {odom_frame}')
            if scan is None or not fresh(scan) or not scan.frame_id:
                issues.append(f'{robot}: waiting for fresh {self.scan_topics[robot]}')
            elif not self.buffer.can_transform(base, scan.frame_id, Time()):
                issues.append(f'{robot}: no {base} <- {scan.frame_id} TF')
            try:
                transform = self.buffer.lookup_transform(odom_frame, base, Time())
                if not fresh(transform.header) or stamp_ns(transform.header.stamp) <= 0:
                    issues.append(f'{robot}: stale {odom_frame} <- {base} TF')
            except TransformException:
                issues.append(f'{robot}: no {odom_frame} <- {base} TF')

        info, rgb = self.camera_info, self.rgb
        if (info is None or rgb is None or not fresh(rgb[0])
                or not info.header.frame_id == rgb[0].frame_id == self.camera_frame
                or (info.width, info.height) != rgb[1:]):
            issues.append(f'Waiting for matching RGB image and CameraInfo in {self.camera_frame}')
        else:
            try:
                camera_calibration(info)
            except ValueError as error:
                issues.append(f'Invalid RGB calibration: {error}')
            if not self.buffer.can_transform(self.base_frames['robot1'], self.camera_frame, Time()):
                issues.append(f'No {self.base_frames["robot1"]} <- {self.camera_frame} TF')
        if not any(endpoint.topic_type == 'geometry_msgs/msg/Twist'
                   for endpoint in self.get_subscriptions_info_by_topic(self.cmd_vel_topic)):
            issues.append(f'No geometry_msgs/msg/Twist subscriber on {self.cmd_vel_topic}')
        return issues

    def preflight(self, request, response):
        issues = self.hardware_problems() if self.run_dir is None else ['Stage 1 has already started']
        response.success = not issues
        response.message = '; '.join(issues) if issues else 'Hardware topics, TF and velocity subscriber ready'
        return response

    def start(self, request, response):
        if self.run_dir is not None:
            response.success = False
            response.message = 'Already started; restart the launch for a clean second run'
            return response
        if not self.use_sim_time:
            issues = self.hardware_problems()
            if issues:
                response.message = '; '.join(issues)
                return response
        self.started_ns = self.get_clock().now().nanoseconds
        if self.started_ns <= 0:
            response.message = 'Wait for the run clock before starting Stage 1'
            return response
        self.root.mkdir(parents=True, exist_ok=True)
        label = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')
        self.run_dir = self.root / f'{label}_{uuid.uuid4().hex[:8]}'
        self.run_dir.mkdir()
        (self.run_dir / 'images').mkdir()
        (self.root / 'latest_run.txt').write_text(str(self.run_dir) + '\n')
        self.started_wall = datetime.now(timezone.utc).isoformat()
        self.images.clear()
        self.pending_images.clear()
        self.saved_images.clear()
        self.summary.clear()
        self.count = 0
        for subscription in self.preflight_subs:
            self.destroy_subscription(subscription)
        self.preflight_subs.clear()
        self.write_summary()
        self.enabled_pub.publish(Bool(data=True))
        response.success = True
        response.message = str(self.run_dir)
        self.get_logger().info(f'Part 1 started: {self.run_dir}')
        return response

    def detect(self, message):
        if self.run_dir is None or self.finishing_ns is not None or stamp_ns(message.header.stamp) < self.started_ns:
            return
        for detection in message.detections:
            if not detection.results or not message.header.frame_id:
                continue
            try:
                marker_id = int(detection.results[0].hypothesis.class_id)
            except ValueError:
                continue
            if marker_id not in self.targets:
                continue
            name, kind, _ = self.targets[marker_id]
            point = detection.results[0].pose.pose.position
            record = {
                'marker_id': marker_id, 'target': name, 'target_type': kind,
                'position_m': {'x': point.x, 'y': point.y, 'z': point.z},
                'frame_id': message.header.frame_id,
                'timestamp': {'sec': message.header.stamp.sec,
                              'nanosec': message.header.stamp.nanosec},
                'sim_time_s' if self.use_sim_time else 'ros_time_s': stamp_ns(message.header.stamp) / 1e9,
                'source': 'camera solvePnP from calibrated RGB image',
            }
            with (self.run_dir / 'detections.jsonl').open('a') as stream:
                stream.write(json.dumps(record, sort_keys=True) + '\n')
            self.target_pub.publish(String(data=json.dumps(record, sort_keys=True)))
            self.count += 1
            current = self.summary.setdefault(name, {
                'marker_id': marker_id, 'target_type': kind,
                'first_detection': record, 'count': 0,
            })
            current['count'] += 1
            current['last_detection'] = record
            if name not in self.saved_images:
                key = stamp_ns(message.header.stamp)
                self.pending_images.add((name, key))
                if key in self.images:
                    self.save_image(name, key, self.images[key])
        if message.detections:
            self.write_summary()

    def on_map(self, grid):
        if grid.header.frame_id == self.map_frame and self.finishing_ns is None:
            self.grid = grid

    def on_explorer_stopped(self, message):
        self.explorer_stopped = message.data
        self.stop_observed_ns = self.get_clock().now().nanoseconds

    def on_odometry(self, robot, message):
        self.odometry[robot] = message
        stamp = stamp_ns(message.header.stamp)
        twist = message.twist.twist
        if (robot == 'robot1' and self.nav_odom is not None
                and message.header.frame_id == self.odom_frames[robot]
                and 0 <= self.get_clock().now().nanoseconds - stamp <= 500_000_000
                and all(map(math.isfinite, (twist.linear.x, twist.linear.y, twist.angular.z)))):
            self.nav_odom.publish(message)
        if (math.hypot(twist.linear.x, twist.linear.y) <= .01 and abs(twist.angular.z) <= .02):
            began = self.stationary_since.get(robot, stamp)
            self.stationary_since[robot] = min(began, stamp)
        else:
            self.stationary_since.pop(robot, None)

    def robot_row(self, robot, now):
        message = self.odometry.get(robot)
        row = {'robot_id': robot, 'x': '', 'y': '', 'yaw': '', 'status': 'unavailable', 'stamp_s': ''}
        if message is None or not 0 <= now - stamp_ns(message.header.stamp) <= 500_000_000:
            return row
        row.update(status='unlocalized', stamp_s=(stamp_ns(message.header.stamp) - self.started_ns) / 1e9)
        if robot != 'robot1':
            amcl = self.amcl.get(robot)
            match = self.scan_matches.get(robot)
            if not valid_parked_estimate(amcl, match, self.map_frame, now):
                return row
        try:
            transform = self.buffer.lookup_transform(self.map_frame, self.base_frames[robot], Time())
        except TransformException:
            return row
        stamp = stamp_ns(transform.header.stamp)
        point = transform.transform.translation
        heading = yaw(transform.transform.rotation)
        if robot != 'robot1':
            pose = match.pose.pose
            if not nearby((point.x, point.y, heading), (pose.position.x, pose.position.y, yaw(pose.orientation))):
                return row
        if 0 <= now - stamp <= 500_000_000 and all(math.isfinite(value) for value in (point.x, point.y, heading)):
            row.update(status='localized', x=point.x, y=point.y, yaw=heading, stamp_s=(stamp - self.started_ns) / 1e9)
        return row

    def on_targets(self, robot, message):
        if self.run_dir is None or self.finishing_ns is not None or message.header.frame_id != self.map_frame:
            return
        now = self.get_clock().now().nanoseconds
        if robot != 'robot1' and self.robot_row(robot, now)['status'] != 'localized':
            return
        for detection in message.detections:
            if not detection.results or detection.header.frame_id != self.map_frame:
                continue
            try:
                marker_id = int(detection.results[0].hypothesis.class_id)
            except ValueError:
                continue
            stamp = stamp_ns(detection.header.stamp)
            found = self.map_targets.get(marker_id)
            point = detection.results[0].pose.pose.position
            if (marker_id not in self.targets or not self.started_ns <= stamp <= now
                    or (found and found[0] >= stamp) or not all(map(math.isfinite, (point.x, point.y, point.z)))):
                continue
            try:
                camera = self.buffer.lookup_transform(
                    self.map_frame, self.camera_frame, Time.from_msg(detection.header.stamp))
                origin = camera.transform.translation
                distance = math.dist((point.x, point.y, point.z), (origin.x, origin.y, origin.z))
            except TransformException:
                distance = math.inf
            # A distant detection has fewer image pixels per metre of pose error.
            if found and distance >= self.target_distances[marker_id]:
                continue
            self.target_distances[marker_id] = distance
            name, kind, count = self.targets[marker_id]
            self.map_targets[marker_id] = (stamp, {
                'target_id': name, 'marker_id': marker_id, 'type': kind, 'x': point.x, 'y': point.y,
                'robots_required': count, 'stamp_s': (stamp - self.started_ns) / 1e9,
            })

    def on_complete(self, message):
        """Only an active run can finish automatically."""
        if self.run_dir is not None:
            self.request_finish()

    def request_finish(self):
        """Use one finish timestamp and stop request for both triggers."""
        if self.finishing_ns is None:
            self.finishing_ns = self.get_clock().now().nanoseconds
            self.enabled_pub.publish(Bool(data=False))
            self.get_logger().info('Stage 1 finish requested. Waiting for the explorer to stop.')

    def finish(self, request, response):
        if self.run_dir is None:
            response.message = 'Start Stage 1 before exporting'
            return response
        # Explicit Save can preserve an unlocalized row at the deadline.
        self.allow_incomplete = True
        self.request_finish()
        if self.edge_upload and self.edge_upload['state'] == 'failed':
            self.start_upload()
        response.success = True
        response.message = str(self.submission or self.run_dir / 'submission')
        return response

    def start_upload(self):
        """Run SSH in the background so ROS callbacks remain responsive."""
        self.edge_upload = {'state': 'uploading'}
        self.write_summary()
        self.upload_job = self.upload_pool.submit(upload_snapshot, self.submission, self.edge_ssh)
        self.get_logger().info(f'Uploading Robot 1 snapshot to {self.edge_ssh}')

    def check_upload(self):
        """Publish the result from the ROS executor thread."""
        if self.upload_job is None or not self.upload_job.done():
            return
        try:
            destination = self.upload_job.result()
        except Exception as error:
            self.edge_upload = {'state': 'failed', 'error': str(error)}
            self.get_logger().error(f'Edge upload failed: {error}. Run Save again to retry the frozen snapshot.')
        else:
            self.edge_upload = {'state': 'uploaded', 'destination': destination}
            self.get_logger().info(f'Edge verified Robot 1 snapshot at {destination}')
        self.upload_job = None
        self.write_summary()

    def maybe_export(self):
        if self.submission is not None:
            self.check_upload()
            return
        if (self.finishing_ns is None or self.grid is None
                or not self.explorer_stopped or self.stop_observed_ns < self.finishing_ns):
            return
        now = self.get_clock().now().nanoseconds
        robots = [self.robot_row(robot, now) for robot in self.robots]
        if self.upload_pool is not None and not self.allow_incomplete and robots[0]['status'] != 'localized':
            self.get_logger().warning(
                'Waiting for fresh Robot 1 map localization before automatic upload. '
                'Use Save at the deadline to preserve an incomplete pose.', throttle_duration_sec=5.)
            return
        for row in robots:
            robot = row['robot_id']
            if robot == 'robot1' or row['status'] != 'unavailable':
                since = self.stationary_since.get(robot, now)
                if row['status'] == 'unavailable' or now - max(since, self.finishing_ns) < 300_000_000:
                    return
        try:
            self.submission = export_stage1(
                self.run_dir / 'submission', self.grid, (now - self.started_ns) / 1e9,
                [row for _, row in sorted(self.map_targets.values(), key=lambda item: item[1]['marker_id'])],
                robots, organizer_transform=self.organizer_transform)
        except (OSError, ValueError) as error:
            self.get_logger().error(f'Stage 1 export failed: {error}', throttle_duration_sec=5.)
            return
        self.get_logger().info(f'Frozen Stage 1 submission saved to {self.submission}')
        if self.upload_pool is not None:
            self.start_upload()

    def image(self, message):
        if self.run_dir is None:
            return
        key = stamp_ns(message.header.stamp)
        self.images[key] = message
        if len(self.images) > 20:
            self.images.pop(next(iter(self.images)))
        for name, requested in list(self.pending_images):
            if key == requested and name not in self.saved_images:
                self.save_image(name, key, message)

    def save_image(self, name, key, message):
        try:
            image = self.bridge.imgmsg_to_cv2(message, desired_encoding='bgr8')
            path = self.run_dir / 'images' / f'{name}_{key}.png'
            if cv2.imwrite(str(path), image):
                self.saved_images.add(name)
                self.pending_images = {item for item in self.pending_images if item[0] != name}
                self.summary[name]['annotated_image'] = str(path.relative_to(self.run_dir))
                self.write_summary()
        except Exception as error:
            self.get_logger().warning(f'Could not save {name} image: {error}')

    def write_summary(self):
        if self.run_dir is None:
            return
        now_ns = self.get_clock().now().nanoseconds
        report = {
            'started_wall_utc': self.started_wall,
            'started_sim_time_s' if self.use_sim_time else 'started_ros_time_s': self.started_ns / 1e9,
            'elapsed_sim_time_s' if self.use_sim_time else 'elapsed_ros_time_s':
                max(0.0, ((self.finishing_ns or now_ns) - self.started_ns) / 1e9),
            'total_detections': self.count,
            'targets': self.summary,
            'map_targets': {marker: row for marker, (_, row) in self.map_targets.items()},
            'robots': [self.robot_row(robot, now_ns) for robot in self.robots],
            'submission': str(self.submission) if self.submission else None,
        }
        if not self.use_sim_time:
            # Floating-point seconds lose nanoseconds on the hardware clock.
            report['started_ns'] = self.started_ns
        if self.edge_upload:
            report['edge_upload'] = self.edge_upload
        content = json.dumps(report, indent=2, sort_keys=True)
        # Save may be polling the upload status from the control shell.
        temporary = self.run_dir / '.timing_summary.tmp'
        temporary.write_text(content + '\n')
        temporary.replace(self.run_dir / 'timing_summary.json')
        if rclpy.ok():
            self.summary_pub.publish(String(data=content))


def main(args=None):
    rclpy.init(args=args)
    node = Part1Recorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.upload_pool is not None:
            node.upload_pool.shutdown()
            node.check_upload()
        node.write_summary()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
