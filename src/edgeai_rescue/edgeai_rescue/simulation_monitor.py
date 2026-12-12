"""Share fleet verification and progress across the simulated robot domains."""

from contextlib import ExitStack
import time

import rclpy
from rclpy.context import Context
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import String

from .ros_support import LATCHED, PoseMonitor
from .traffic_node import Traffic
from .verifier_node import VerifierNode


def monitor_fleet(cleanup):
    monitors, executors, robot_nodes = [], [], {}

    def snapshot():
        return {robot: pose for monitor in monitors for robot, pose in monitor.snapshot().items()}

    def add_executor(node):
        executor = SingleThreadedExecutor(context=node.context)
        cleanup.callback(executor.shutdown)
        executor.add_node(node)
        executors.append(executor)

    verifier = VerifierNode(snapshot=snapshot)
    cleanup.callback(verifier.destroy_node)
    cleanup.callback(verifier.evidence.close)
    domains = verifier.declare_parameter('robot_domains', [-1]).value
    robots = verifier.config['robots']
    if (len(domains) != len(robots) or not all(0 <= domain <= 232 for domain in domains)
            or len(domains) != len(set(domains)) or domains[0] != verifier.context.get_domain_id()):
        raise ValueError('Specify one distinct ROS domain per robot, with the verifier in the first domain')
    control_offset = verifier.declare_parameter('control_offset_x', 0.).value
    add_executor(verifier)

    for (robot, start), domain in zip(robots.items(), domains):
        node = verifier
        if domain != domains[0]:
            context = Context()
            context.init(args=[], domain_id=domain)
            cleanup.callback(context.try_shutdown)
            node = Node(f'rescue_simulation_monitor_{robot}', context=context, use_global_arguments=False,
                        parameter_overrides=[Parameter('use_sim_time', value=True),
                                             Parameter('control_offset_x', value=control_offset)])
            cleanup.callback(node.destroy_node)
            add_executor(node)
        robot_nodes[robot] = node
        monitors.append(PoseMonitor(node, {**verifier.config, 'robots': {robot: start}}))

    traffic_enabled = verifier.declare_parameter('enable_traffic', False).value
    if traffic_enabled:
        traffic = Traffic(verifier, verifier.config, robot_nodes)
        cleanup.callback(traffic.evidence.close)

    followers = [node for node in robot_nodes.values() if node is not verifier]
    # Topic forwarding is one-way from the verifier/leader. Each peer node makes
    # its own motion lock and obstacle cloud from the same timestamped snapshot.
    if followers:
        topics = ['/rescue/verification', '/rescue/progress']
        if traffic_enabled:
            topics.append('/rescue/traffic')
        for topic in topics:
            outputs = [node.create_publisher(String, topic, LATCHED) for node in followers]

            def forward(message, publishers=outputs):
                for publisher in publishers:
                    publisher.publish(message)

            verifier.create_subscription(String, topic, forward, LATCHED)
    return executors


def main(args=None):
    rclpy.init(args=args)
    try:
        with ExitStack() as cleanup:
            executors = monitor_fleet(cleanup)
            while rclpy.ok():
                for executor in executors:
                    executor.spin_once(timeout_sec=0.)
                time.sleep(.001)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
