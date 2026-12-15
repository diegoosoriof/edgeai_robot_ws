"""Part 1 start gate, raw-map fallback, and ArUco camera sweeps."""

import math

from action_msgs.msg import GoalStatus
from nav2_msgs.action import Spin
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, Empty

from mrtsp_exploration_ros2.explorer_node import MRTSPExplorerNode
from mrtsp_exploration_ros2.occupancy_grid import OccupancyGridAdapter
from mrtsp_exploration_ros2.wfd_frontier import extract_frontiers


FAILED_FRONTIER_RETRY_NS = 30_000_000_000


class Part1Explorer(MRTSPExplorerNode):
    def __init__(self):
        super().__init__()
        self.run_enabled = False
        self.scan_in_progress = False
        self.final_sweep_attempted = False
        self.failed_frontiers = {}
        self.sweep_handle = None
        self.spin_client = ActionClient(self, Spin, '/spin')
        latch = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.stopped_pub = self.create_publisher(Bool, '/part1/explorer_stopped', latch)
        # Completion is a one-shot event. Never replay a previous run's finish.
        self.complete_pub = self.create_publisher(Empty, '/part1/exploration_complete', 1)
        self.create_subscription(
            Bool, '/part1/run_enabled', self.on_run_enabled, latch,
        )
        self.publish_stopped()
        self.get_logger().info('Part 1 explorer ready; waiting for /part1/start')

    def on_run_enabled(self, message):
        if self.run_enabled == message.data:
            return
        self.run_enabled = message.data
        if self.run_enabled:
            self.get_logger().info('Part 1 start received; planning frontier goals')
        else:
            if self.goal_in_progress:
                self._request_active_goal_cancel('Stage 1 finished')
            if self.sweep_handle is not None:
                self.sweep_handle.cancel_goal_async()
        self.publish_stopped()

    def publish_stopped(self):
        self.stopped_pub.publish(Bool(data=not (self.run_enabled or self.goal_in_progress or self.scan_in_progress)))

    def _on_timer(self):
        if not self.run_enabled or self.scan_in_progress:
            return
        super()._on_timer()

    def _compute_frontier_context(self, robot_state):
        optimized_map, frontiers, map_adapter = super()._compute_frontier_context(robot_state)
        if frontiers:
            return optimized_map, frontiers, map_adapter

        # Smoothing, free-space dilation and the normal minimum cluster size
        # can hide small unknown regions. Check the raw scan map before ending.
        frontiers = extract_frontiers(
            map_adapter.to_paper_image(),
            map_adapter,
            OccupancyGridAdapter(self.costmap_msg, occupied_threshold=self.occ_threshold),
            robot_world_position=robot_state.position,
            min_frontier_size_cells=1,
            occ_threshold=self.occ_threshold,
        )
        if frontiers:
            self._log_throttled(
                'raw_frontiers', 'info', f'Found {len(frontiers)} remaining frontiers on the raw SLAM map'
            )
        return optimized_map, frontiers, map_adapter

    def _handle_exploration_complete(self, robot_state, optimized_map_msg):
        if not self.final_sweep_attempted:
            self.final_sweep_attempted = True
            if self.start_camera_sweep('No frontiers remain; sweeping the camera in place'):
                # The turn may expose more of the live map. Let the next
                # planning cycle check again before declaring completion.
                return
        was_complete = self.exploration_complete
        super()._handle_exploration_complete(robot_state, optimized_map_msg)
        if self.exploration_complete and not was_complete:
            self.complete_pub.publish(Empty())

    def _compute_frontier_order(self, frontiers, map_adapter, robot_state):
        now = self.get_clock().now().nanoseconds
        self.failed_frontiers = {
            goal: retry_at for goal, retry_at in self.failed_frontiers.items() if retry_at > now
        }
        if not self.failed_frontiers:
            return super()._compute_frontier_order(frontiers, map_adapter, robot_state)

        # A frontier can shift slightly with SLAM updates. Try other regions
        # first, but let the failed area become eligible again as the map grows.
        tolerance = self._frontier_match_tolerance_m()
        available = [
            index for index, frontier in enumerate(frontiers)
            if all(math.dist(frontier.center_point, goal) > tolerance for goal in self.failed_frontiers)
        ]
        if not available:
            return []
        order = super()._compute_frontier_order(
            [frontiers[index] for index in available], map_adapter, robot_state,
        )
        return [available[index] for index in order]

    def _goal_result_callback(self, future, dispatch_id, goal_kind):
        current = dispatch_id == self.current_dispatch_id
        try:
            status = future.result().status
        except Exception:
            status = None
        if (self.run_enabled and current and goal_kind == 'frontier'
                and status == GoalStatus.STATUS_ABORTED and self.active_target is not None):
            target = tuple(self.active_target)
            self.failed_frontiers[target] = self.get_clock().now().nanoseconds + FAILED_FRONTIER_RETRY_NS
            self.get_logger().info(f'Deferring failed frontier at ({target[0]:.2f}, {target[1]:.2f})')
        super()._goal_result_callback(future, dispatch_id, goal_kind)
        if self.run_enabled and current and goal_kind == 'frontier' and status == GoalStatus.STATUS_SUCCEEDED:
            self.start_camera_sweep()
        self.publish_stopped()

    def _goal_response_callback(self, future, dispatch_id, goal_kind):
        super()._goal_response_callback(future, dispatch_id, goal_kind)
        if not self.run_enabled and self.goal_handle is not None:
            self._request_active_goal_cancel('Stage 1 finished while waiting for goal acceptance')
        self.publish_stopped()

    def start_camera_sweep(self, reason='Sweeping the camera after reaching a frontier'):
        if not self.spin_client.server_is_ready():
            self.get_logger().warning('Spin action unavailable; continuing exploration')
            return False
        goal = Spin.Goal()
        goal.target_yaw = 2.0 * math.pi
        goal.time_allowance.sec = 25
        self.scan_in_progress = True
        self.spin_client.send_goal_async(goal).add_done_callback(self.on_sweep_response)
        self.get_logger().info(reason)
        return True

    def on_sweep_response(self, future):
        try:
            handle = future.result()
            if handle is None or not handle.accepted:
                self.scan_in_progress = False
                self.publish_stopped()
                return
            self.sweep_handle = handle
            if not self.run_enabled:
                handle.cancel_goal_async()
            handle.get_result_async().add_done_callback(self.on_sweep_result)
        except Exception as error:
            self.scan_in_progress = False
            self.publish_stopped()
            self.get_logger().warning(f'Camera sweep could not start: {error}')

    def on_sweep_result(self, future):
        self.sweep_handle = None
        self.scan_in_progress = False
        self.publish_stopped()
        try:
            self.get_logger().info(f'Camera sweep ended with status {future.result().status}')
        except Exception as error:
            self.get_logger().warning(f'Camera sweep ended without result: {error}')


def main(args=None):
    rclpy.init(args=args)
    node = Part1Explorer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
