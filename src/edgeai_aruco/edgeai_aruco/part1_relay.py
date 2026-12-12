"""Share the explorer's map with one parked robot and relay its state back."""

from threading import Thread

from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.context import Context
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage


class ParkedRobotRelay(Node):
    def __init__(self):
        super().__init__('part1_relay')
        domain = self.declare_parameter('source_domain', -1).value
        scan_topic = self.declare_parameter('source_scan_topic', '/lidar/scan').value
        odom_topic = self.declare_parameter('source_odom_topic', '/odom').value
        odom_frame = self.declare_parameter('source_odom_frame', '').value
        base_frame = self.declare_parameter('source_base_frame', '').value
        prefix = self.get_namespace().lstrip('/')
        if domain < 0 or domain == self.context.get_domain_id() or not all((prefix, odom_frame, base_frame)):
            raise ValueError('The relay requires a robot namespace, its TF frames, and a separate source domain')
        self.frames = {odom_frame: f'{prefix}/odom', base_frame: f'{prefix}/base_footprint'}
        self.odom_frame = odom_frame
        self.driver_frame_prefix = f'{prefix}/driver/'
        self.scan_pub = self.create_publisher(LaserScan, 'scan', qos_profile_sensor_data)
        self.odom_pub = self.create_publisher(Odometry, 'odom', qos_profile_sensor_data)
        self.tf_pub = self.create_publisher(TFMessage, '/tf', 100)
        static_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.static_pub = self.create_publisher(TFMessage, '/tf_static', static_qos)
        self.static_transforms = {}
        self.last_map = None
        self.amcl_pub = self.create_publisher(PoseWithCovarianceStamped, 'amcl_pose', qos_profile_sensor_data)
        self.match_pub = self.create_publisher(PoseWithCovarianceStamped, 'scan_match', static_qos)

        self.source_context = Context()
        self.source_context.init(args=[], domain_id=domain)
        self.source = Node('stage1_sensor_reader', namespace=self.get_namespace(),
                           context=self.source_context, use_global_arguments=False,
                           enable_rosout=False, start_parameter_services=False)
        self.source.create_subscription(LaserScan, scan_topic, self.on_scan, qos_profile_sensor_data)
        self.source.create_subscription(Odometry, odom_topic, self.on_odom, qos_profile_sensor_data)
        self.source.create_subscription(TFMessage, '/tf', self.on_tf, qos_profile_sensor_data)
        self.source.create_subscription(TFMessage, '/tf_static', self.on_static_tf, static_qos)
        self.source.create_subscription(PoseWithCovarianceStamped, '/part1_localization/amcl_pose',
                                        self.amcl_pub.publish, qos_profile_sensor_data)
        self.source.create_subscription(PoseWithCovarianceStamped, '/part1_localization/scan_match',
                                        self.match_pub.publish, static_qos)
        self.shared_map = self.source.create_publisher(OccupancyGrid, '/part1/shared_map', static_qos)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, static_qos)
        self.source_executor = SingleThreadedExecutor(context=self.source_context)
        self.source_executor.add_node(self.source)
        self.worker = Thread(target=self.source_executor.spin, name=f'{prefix}-sensor-reader')
        self.worker.start()
        self.get_logger().info(f'Sharing the map and relaying parked-robot state from ROS domain {domain}')

    def on_map(self, grid):
        if grid.header.frame_id != 'map':
            return
        previous = self.last_map
        if (previous is not None
                and (grid.info.width, grid.info.height, grid.info.resolution, grid.info.origin)
                == (previous.info.width, previous.info.height, previous.info.resolution, previous.info.origin)
                and grid.data == previous.data):
            return
        self.shared_map.publish(grid)
        self.last_map = grid

    def frame(self, name):
        return self.frames.get(name, self.driver_frame_prefix + name) if name else ''

    def on_scan(self, message):
        message.header.frame_id = self.frame(message.header.frame_id)
        self.scan_pub.publish(message)

    def on_odom(self, message):
        message.header.frame_id = self.frame(message.header.frame_id)
        message.child_frame_id = self.frame(message.child_frame_id)
        self.odom_pub.publish(message)

    def local_transforms(self, message, *, include_localization=False):
        for transform in message.transforms:
            if (include_localization and transform.header.frame_id == 'map'
                    and transform.child_frame_id == self.odom_frame):
                # Only this robot's map anchor joins the shared TF graph.
                transform.child_frame_id = self.frames[self.odom_frame]
                yield transform
                continue
            if {transform.header.frame_id, transform.child_frame_id} & {'map', 'world'}:
                continue
            transform.header.frame_id = self.frame(transform.header.frame_id)
            transform.child_frame_id = self.frame(transform.child_frame_id)
            yield transform

    def on_tf(self, message):
        transforms = list(self.local_transforms(message, include_localization=True))
        if transforms:
            self.tf_pub.publish(TFMessage(transforms=transforms))

    def on_static_tf(self, message):
        for transform in self.local_transforms(message):
            self.static_transforms[transform.child_frame_id] = transform
        self.static_pub.publish(TFMessage(transforms=list(self.static_transforms.values())))

    def stop(self):
        self.source_executor.shutdown()
        self.worker.join()
        self.source.destroy_node()
        self.source_context.try_shutdown()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ParkedRobotRelay()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.stop()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
