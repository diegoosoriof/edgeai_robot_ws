"""Connect the standalone S1 coordinator to one robot in the Part 2 ROS graph."""

from collections import deque
import json
import math
import signal
import time
import uuid

from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid as MapMessage, Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from .edge_coordinator import BackupGoal, EdgeCoordinator, NavigationReport, NavigationStatus, RobotObservation
from .geometry import OccupancyGrid, Pose2D
from .navigation import Navigation
from .ros_support import JsonEvidence, LATCHED, load_config, seconds, steady_timer, yaw
from .verification import LocalizedPose, MeasuredVelocity


class GazeboRobotAdapter:
    """Use the verifier's localization samples and the existing Nav2 action client."""

    def __init__(self, robot, frame, navigation, record):
        self.robot, self.frame, self.navigation, self.record = robot, frame, navigation, record
        self.verification = {}
        self.pending = self.goal = self.job = None
        self.distance_remaining = None
        self.last_status = None

    @property
    def in_flight(self):
        return self.job is not None and self.job.status in ('PENDING', 'ACTIVE')

    @property
    def can_move(self):
        return (self.in_flight and self.job.status == 'ACTIVE' and not self.job.cancel_requested
                and self.pending is None)

    @property
    def sample_time(self):
        return self.verification.get('time', 0.)

    def update_verification(self, message):
        try:
            data = json.loads(message.data)
            if not math.isfinite(data['time']):
                raise ValueError('Non-finite verification time')
            # Delay and replay must not replace a more recent observation.
            if data['time'] > self.sample_time:
                self.verification = data
        except (KeyError, TypeError, ValueError):
            self.verification = {}

    def observe(self, now):
        data = self.verification
        if not 0. < self.sample_time <= now:
            return {}
        try:
            item = data['poses'][self.robot]
            estimate = LocalizedPose(Pose2D(float(item['x']), float(item['y']), float(item['yaw'])),
                                     float(item['tf_stamp']), float(item['pose_stamp']), float(item['scan_stamp']),
                                     float(item['xy_variance']), float(item['yaw_variance']))
            report = None
            if self.pending is not None:
                report = NavigationReport(self.pending.id, NavigationStatus.PENDING)
            elif self.job is not None:
                report = NavigationReport(self.goal.id, NavigationStatus(self.job.status))
            return {self.robot: RobotObservation(self.sample_time, data['map_frame'], self.navigation.ready(),
                                                 data['localized'][self.robot] is True, estimate, report)}
        except (KeyError, TypeError, ValueError):
            return {}

    def dispatch(self, goal):
        if goal.robot != self.robot or goal.frame != self.frame:
            raise ValueError('Goal addressed to the wrong robot or map frame')
        self.pending = goal

    def _feedback(self, goal_id, message):
        if self.goal is not None and self.goal.id == goal_id:
            distance = message.feedback.distance_remaining
            self.distance_remaining = float(distance) if math.isfinite(distance) else None

    def advance(self, allow_dispatch):
        if self.job is not None and self.job.status != self.last_status:
            self.last_status = self.job.status
            handle = self.job.handle
            self.record('action_status', goal_id=self.goal.id, status=self.job.status,
                        nav2_goal_id=bytes(handle.goal_id.uuid).hex() if handle is not None else None)
        # A cancel request does not retire the Nav2 goal until its terminal result arrives.
        if allow_dispatch and self.pending is not None and not self.in_flight:
            self.goal, self.pending = self.pending, None
            goal = self.goal
            self.last_status = self.distance_remaining = None
            if isinstance(goal, BackupGoal):
                self.job = self.navigation.backup(self.robot, goal.distance)
                self.record('dispatch', goal_id=goal.id, label=goal.label, distance=goal.distance)
            else:
                self.job = self.navigation.navigate_pose(
                    self.robot, (goal.pose.x, goal.pose.y, goal.pose.yaw),
                    feedback_callback=lambda message: self._feedback(goal.id, message))
                self.record('dispatch', goal_id=goal.id, label=goal.label, pose=vars(goal.pose))

    def cancel(self, goal):
        if self.pending is not None and goal.id == self.pending.id:
            self.pending = None
        if self.in_flight and goal.id == self.goal.id and not self.job.cancel_requested:
            self.navigation.cancel(self.robot)
            self.record('cancel_requested', goal_id=goal.id)

    def stop(self, robot):
        if robot != self.robot:
            raise ValueError('Stop addressed to the wrong robot')
        self.pending = None
        if self.in_flight:
            self.cancel(self.goal)


class GazeboRosNode(Node):
    """ROS I/O shared by the same-process demo and the network bridge."""

    def __init__(self, node_name, evidence_file):
        super().__init__(node_name)
        self.config = load_config(self)
        self.robot = self.declare_parameter('robot_name', '').value
        if not self.robot:
            self.robot, = self.config['robots']
        self.declare_parameter('footprint', [-.23, -.17, .20, -.17, .20, .17, -.23, .17])
        self.declare_parameter('control_offset_x', 0.)
        self.declare_parameter('evidence_dir', 'rescue_evidence')
        self.traffic_enabled = self.declare_parameter('enable_traffic', False).value
        self.footprint = np.asarray(self.get_parameter('footprint').value).reshape(-1, 2).tolist()
        robot_config = {**self.config, 'robots': {self.robot: self.config['robots'][self.robot]}}
        navigation = Navigation(self, robot_config, self.footprint, self.get_parameter('control_offset_x').value,
                                traffic=self.traffic_enabled)
        self.adapter = GazeboRobotAdapter(self.robot, self.config['map_frame'], navigation, self.record)
        if len(self.config['robots']) > 1:
            evidence_file = f'{self.robot}_{evidence_file}'
        self.evidence = JsonEvidence(self.get_parameter('evidence_dir').value, evidence_file)
        self.odom = None
        self.odom_history = deque(maxlen=32)
        self.last_state = self.last_activation = None
        self.max_gap = self.config['localization']['max_observation_gap']
        self.lock_pub = self.create_publisher(Bool, f'/{self.robot}/mission_stop', 1)
        self.zero_pub = self.create_publisher(Twist, f'/{self.robot}/mux_cmd_vel', 1)
        self.state_pub = self.create_publisher(String, '/rescue/state', LATCHED)
        self.progress_pub = self.create_publisher(String, '/rescue/progress', LATCHED)
        self.target_pub = self.create_publisher(String, '/rescue/active_target', LATCHED)
        self.create_subscription(MapMessage, '/map', self.on_map, LATCHED)
        self.create_subscription(String, '/rescue/verification', self.adapter.update_verification, LATCHED)
        self.create_subscription(Odometry, f'/{self.robot}/odom', self.on_odom, qos_profile_sensor_data)
        service_prefix = f'/{self.robot}' if len(self.config['robots']) > 1 else ''
        self.create_service(Trigger, f'{service_prefix}/rescue/start', self.on_start)
        self.create_service(Trigger, f'{service_prefix}/rescue/stop', self.on_stop)
        self.timer = steady_timer(self, .05, self.tick)

    def record(self, event, **values):
        self.evidence.write({'event': event, 'time': self.get_clock().now().nanoseconds * 1e-9,
                             'monotonic': time.monotonic(), **values})
        if event not in ('observation', 'telemetry_tx'):
            self.get_logger().info(f'{event}: {values}')

    def observation_health(self, observation, now):
        return bool(observation is not None and 0. <= now - observation.stamp <= self.max_gap
                    and observation.available and observation.localized
                    and observation.frame == self.config['map_frame']
                    and observation.estimate.valid(now, self.config['localization']))

    def on_stop(self, request, response):
        self.stop_mission('Stopped by operator')
        response.success, response.message = True, 'Mission stop requested and velocity lock asserted'
        return response

    def on_odom(self, message):
        pose, twist = message.pose.pose.position, message.twist.twist
        odom = {'stamp': seconds(message.header.stamp), 'x': pose.x, 'y': pose.y,
                'linear_x': twist.linear.x, 'angular_z': twist.angular.z,
                'linear_speed': math.hypot(twist.linear.x, twist.linear.y, twist.linear.z),
                'angular_speed': math.hypot(twist.angular.x, twist.angular.y, twist.angular.z)}
        self.odom = odom if all(map(math.isfinite, odom.values())) else None
        if self.odom is None or (self.odom_history and odom['stamp'] < self.odom_history[-1]['stamp']):
            self.odom_history.clear()
        if self.odom is not None:
            self.odom_history.append(odom)

    def measured_velocity(self, stamp):
        # A rolling window catches speed excursions between verifier snapshots.
        samples = [item for item in self.odom_history if 0. <= stamp - item['stamp'] <= .25]
        if not samples:
            return None
        return MeasuredVelocity(samples[-1]['stamp'], max(item['linear_speed'] for item in samples),
                                max(item['angular_speed'] for item in samples))

    def publish_lock(self, locked):
        self.lock_pub.publish(Bool(data=locked))
        if locked:
            self.zero_pub.publish(Twist())

    def publish_ros_progress(self, report, active):
        activation = {'run_id': report['run_id'], 'target': next(iter(active), ''), 'active': active}
        if activation != self.last_activation:
            self.target_pub.publish(String(data=json.dumps(activation)))
            self.last_activation = activation
        self.state_pub.publish(String(data=report['state']))
        self.progress_pub.publish(String(data=json.dumps(report)))

    def record_observation(self, state, observation, healthy, locked):
        if self.odom is not None or observation is not None:
            self.record('observation', state=state, motion_locked=locked, odom=self.odom,
                        localization_stamp=observation.stamp if observation is not None else None,
                        pose=vars(observation.estimate.pose) if healthy else None,
                        distance_remaining=self.adapter.distance_remaining)


def occupancy_grid(message):
    info, origin = message.info, message.info.origin
    return OccupancyGrid(np.asarray(message.data).reshape(info.height, info.width),
                         info.resolution, (origin.position.x, origin.position.y, yaw(origin.orientation)))


class GazeboEdgeNode(GazeboRosNode):
    def __init__(self):
        super().__init__('rescue_gazebo_edge', 'edge_gazebo.jsonl')
        self.declare_parameter('autostart_mission', True)
        self.coordinator = None
        self.stop_before_map = None
        self.run_id = uuid.uuid4().hex
        self.last_observation = 0.

    def on_map(self, message):
        if self.coordinator is not None or message.header.frame_id != self.config['map_frame']:
            return
        try:
            grid = occupancy_grid(message)
            self.coordinator = EdgeCoordinator(self.config, grid, self.footprint, self.adapter)
            if self.stop_before_map is not None:
                self.coordinator.stop(self.stop_before_map)
            elif self.get_parameter('autostart_mission').value:
                self.start_mission()
        except ValueError as error:
            self.get_logger().error(f'Cannot start Edge demonstration: {error}')

    def start_mission(self):
        self.coordinator.submit_plan({'tasks': [{'id': 'normal', 'target': 'S1'}]})

    def on_start(self, request, response):
        if self.coordinator is None:
            response.message = 'Waiting for the mission map'
            return response
        try:
            self.start_mission()
        except (RuntimeError, ValueError) as error:
            response.message = str(error)
        else:
            response.success, response.message = True, 'Standalone S1 mission submitted'
        return response

    def stop_mission(self, reason):
        if self.coordinator is None:
            self.stop_before_map = reason
        else:
            self.coordinator.stop(reason)
        self.adapter.stop(self.robot)
        self.publish_lock(True)

    def tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        coordinator = self.coordinator
        observation = self.adapter.observe(now).get(self.robot)
        stamp = self.adapter.sample_time
        fresh = 0. < stamp <= now and now - stamp <= self.max_gap
        healthy = self.observation_health(observation, now)
        if coordinator is not None and coordinator.mission is not None:
            last_tick = coordinator.last_tick
            if last_tick is not None and now < last_tick:
                self.stop_mission('Simulation clock moved backwards')
            # /clock and verification arrive independently. Give a sample sent
            # just ahead of this node's clock time to become usable.
            elif now > (last_tick or 0.) and (now - self.last_observation > self.max_gap
                                             or self.last_observation < stamp <= now):
                coordinator.tick(now)
                if fresh:
                    self.last_observation = stamp

        mission = coordinator.mission if coordinator is not None else None
        moving = mission.moving_robots if mission is not None else set()
        self.adapter.advance(healthy and self.robot in moving)
        locked = not (healthy and self.robot in moving and self.adapter.can_move)
        self.publish_lock(locked)
        self.publish_progress(now, mission, observation, healthy, locked)

    def publish_progress(self, now, mission, observation, healthy, locked):
        active = mission.active if mission is not None else {}
        state = mission.state.name if mission is not None else 'WAITING_FOR_PLAN'
        report = {'time': now, 'run_id': self.run_id, 'state': state,
                  'localized': {self.robot: healthy}, 'motion_locked': locked,
                  'moving_robots': [] if locked else [self.robot]}
        if mission is not None:
            report.update(mission.summary())
        self.publish_ros_progress(report, active)
        if state != self.last_state:
            self.record('mission_state', state=state, reason=report.get('reason'), tasks=report.get('tasks'))
            self.last_state = state
        self.record_observation(state, observation, healthy, locked)


def run_ros_node(node_type, args):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = node_type()
    stopping = False

    def request_shutdown(signum, frame):
        nonlocal stopping
        stopping = True

    handlers = {sig: signal.signal(sig, request_shutdown) for sig in (signal.SIGINT, signal.SIGTERM)}
    try:
        # Set a flag instead of injecting KeyboardInterrupt during an rclpy
        # message conversion. Keep the ROS context alive for cancel and zero.
        while rclpy.ok() and not stopping:
            rclpy.spin_once(node, timeout_sec=.1)
    except rclpy.executors.ExternalShutdownException:
        pass
    finally:
        try:
            if rclpy.ok():
                node.stop_mission('Simulation node shutting down')
                deadline = time.monotonic() + 1.
                while node.adapter.in_flight and time.monotonic() < deadline:
                    rclpy.spin_once(node, timeout_sec=.05)
        finally:
            node.evidence.close()
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
            for sig, previous in handlers.items():
                signal.signal(sig, previous)


def main(args=None):
    run_ros_node(GazeboEdgeNode, args)
