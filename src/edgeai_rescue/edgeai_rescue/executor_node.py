"""Run the standard rescue task graph or an operator-provided plan through Nav2."""

import json
import uuid

from geometry_msgs.msg import PoseArray, Twist
from nav_msgs.msg import OccupancyGrid as MapMessage
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from .executor import DEFAULTS, ExecutorInputs, MissionExecutor, MissionState
from .geometry import OccupancyGrid, staging_poses, target_slots
from .launch_support import footprint_paddings
from .mission_plan import target_catalog, validate_plan
from .navigation import Navigation
from .ros_support import JsonEvidence, LATCHED, load_config, pose_message, steady_timer, yaw
from .scheduler import TravelModel


PLAN_QOS = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
MODEL_DEFAULTS = {'staging_margin': .3, 'nominal_speed': .25, 'leg_overhead': 4.}


class ExecutorNode(Node):
    def __init__(self):
        super().__init__('rescue_task_executor')
        self.config = load_config(self)
        _, self.global_footprint_padding = footprint_paddings(self.config)
        self.robot_names = list(self.config['robots'])
        self.declare_parameter('evidence_dir', 'rescue_evidence')
        self.declare_parameter('footprint', [-.23, -.17, .20, -.17, .20, .17, -.23, .17])
        self.declare_parameter('control_offset_x', 0.)
        # mission.yaml `executor:` values are defaults; ROS parameters override them.
        configured = {**DEFAULTS, **MODEL_DEFAULTS, **(self.config.get('executor') or {})}
        self.settings = {}
        for key, value in configured.items():
            value = int(value) if key.startswith('max_') else float(value)
            self.declare_parameter(key, value)
            self.settings[key] = self.get_parameter(key).value
        self.footprint = np.asarray(self.get_parameter('footprint').value).reshape(-1, 2).tolist()
        self.navigation = Navigation(self, self.config, self.footprint, self.get_parameter('control_offset_x').value)
        self.evidence = JsonEvidence(self.get_parameter('evidence_dir').value, 'executor_events.jsonl')
        self.map_grid = self.geometry = self.travel = None
        self.mission, self.plan, self.run_id = None, None, ''
        self.verification, self.last_state = {}, None
        self.state_pub = self.create_publisher(String, '/rescue/state', LATCHED)
        self.progress_pub = self.create_publisher(String, '/rescue/progress', LATCHED)
        self.target_pub = self.create_publisher(String, '/rescue/active_target', LATCHED)
        self.goals_pub = self.create_publisher(PoseArray, '/rescue/goals', LATCHED)
        self.locks = {robot: self.create_publisher(Bool, f'/{robot}/mission_stop', 1) for robot in self.robot_names}
        self.stops = {robot: self.create_publisher(Twist, f'/{robot}/mux_cmd_vel', 1) for robot in self.robot_names}
        self.map_sub = self.create_subscription(MapMessage, '/map', self.on_map, LATCHED)
        self.standard_plan = None
        standard = self.declare_parameter('standard_mission', False).value
        autostart = self.declare_parameter('autostart_mission', True).value
        if standard:
            self.standard_plan = validate_plan([
                {'id': 'S1', 'target': 'S1'}, {'id': 'C1', 'target': 'C1', 'depends_on': ['S1']}
            ], target_catalog(self.config), len(self.robot_names))
            if self.standard_plan['rejected']:
                raise ValueError(f"Standard rescue tasks unavailable: {self.standard_plan['rejected']}")
            self.standard_plan['plan_id'] = 'standard_rescue'
            self.start_service = self.create_service(Trigger, '/rescue/start', self.start)
        else:
            self.plan_sub = self.create_subscription(String, '/rescue/mission_plan', self.on_plan, PLAN_QOS)
        self.verification_sub = self.create_subscription(String, '/rescue/verification',
            lambda message: setattr(self, 'verification', json.loads(message.data)), LATCHED)
        self.stop_service = self.create_service(Trigger, '/rescue/stop', self.stop)
        self.timer = steady_timer(self, .1, self.tick)
        if standard and autostart:
            self.accept_plan(self.standard_plan)
        else:
            trigger = '/rescue/start' if standard else '/rescue/mission_plan'
            self.get_logger().info(f'Task executor ready with {len(self.robot_names)} robot(s), waiting for {trigger}')

    def start(self, request, response):
        if self.mission and not self.mission.terminal:
            response.success, response.message = False, 'Mission already running'
        else:
            self.accept_plan(self.standard_plan)
            response.success, response.message = True, 'Rescue mission started'
        return response

    # ----------------------------------------------------------------- inputs
    def on_map(self, message):
        try:
            if message.header.frame_id != self.config['map_frame']:
                raise ValueError('Occupancy map frame must be map')
            info, origin = message.info, message.info.origin
            grid = OccupancyGrid(np.asarray(message.data).reshape(info.height, info.width),
                                 info.resolution, (origin.position.x, origin.position.y, yaw(origin.orientation)))
        except ValueError as error:
            self.get_logger().error(str(error))
            return
        geometry = {}
        for name, target in self.config['targets'].items():
            try:
                staging = staging_poses(target, grid, self.footprint, self.settings['staging_margin'],
                                        padding=self.global_footprint_padding)
            except ValueError as error:
                self.get_logger().warning(f'{error}; using the unchecked direct staging pose')
                staging = staging_poses(target, margin=self.settings['staging_margin'])
            geometry[name] = {'slots': target_slots(target), 'staging': staging,
                              'radius': float(target['radius']), 'hold': float(target['hold_seconds'])}
        travel = TravelModel(grid, self.settings['nominal_speed'], self.settings['leg_overhead'])
        # Distance fields of every slot and staging pose, before any plan arrives.
        travel.prepare([pose for item in geometry.values() for pose in item['slots']+item['staging']])
        self.map_grid, self.geometry, self.travel = grid, geometry, travel
        self.evidence.write({'event': 'geometry', 'targets': geometry})
        goals = PoseArray()
        goals.header.frame_id, goals.header.stamp = self.config['map_frame'], self.get_clock().now().to_msg()
        goals.poses = [pose_message(pose, goals.header.stamp).pose
                       for item in geometry.values() for pose in item['slots']+item['staging']]
        self.goals_pub.publish(goals)

    def on_plan(self, message):
        try:
            plan = json.loads(message.data)
        except json.JSONDecodeError as error:
            self.get_logger().error(f'Ignoring malformed plan: {error}')
            return
        self.accept_plan(plan)

    def accept_plan(self, plan):
        now = self.get_clock().now().nanoseconds*1e-9
        self.evidence.write({'time': now, 'event': 'plan_received', 'plan': plan})
        if not plan.get('valid'):
            self.get_logger().error(f'Plan {plan.get("plan_id")} is not executable: {plan.get("reason")}; '
                                    'robots remain in safe mode')
            return
        unknown = {task['target'] for task in plan['tasks']} - set(self.config['targets'])
        if unknown:
            self.get_logger().error(f'Plan references unknown targets {sorted(unknown)}; ignored')
            return
        if self.mission is not None and not self.mission.terminal:
            self.get_logger().warning('New plan preempts the running mission')
            self.navigation.cancel_all()
        self.plan, self.run_id = plan, f'{plan.get("plan_id", "plan")}_{uuid.uuid4().hex[:6]}'
        starts = {name: (pose['x'], pose['y'], pose['yaw']) for name, pose in self.config['robots'].items()}
        self.mission = MissionExecutor(plan, self.geometry or {}, self.robot_names, self.travel,
                                        self.settings, starts)
        self.publish_activation({})
        self.get_logger().info(f'Executing plan {plan.get("plan_id")} as run {self.run_id}: ' +
                               ', '.join(f'{task["id"]}={task["target"]}<-{task["depends_on"]}'
                                         for task in plan['tasks']))

    def stop(self, request, response):
        now = self.get_clock().now().nanoseconds*1e-9
        if self.mission is not None:
            self.apply(now, self.mission.stop(now, 'Stopped by operator'))
        self.navigation.cancel_all()
        response.success, response.message = True, 'Mission stopped; velocity locks active'
        return response

    # ----------------------------------------------------------------- loop
    def publish_activation(self, active):
        self.target_pub.publish(String(data=json.dumps({
            'run_id': self.run_id, 'target': next(iter(active), ''), 'active': active})))

    def apply(self, now, effects):
        for kind, *values in effects:
            record = {'time': now, 'run_id': self.run_id, 'event': kind, 'values': values}
            self.evidence.write(record)
            if kind == 'navigate':
                robot, pose, label = values
                self.navigation.navigate_pose(robot, pose)
                self.get_logger().info(f'sim={now:.2f} {robot} -> {label} ({pose[0]:.2f}, {pose[1]:.2f})')
            elif kind == 'backup':
                self.navigation.backup(values[0], values[1])
            elif kind == 'cancel':
                self.navigation.cancel(values[0])
            elif kind == 'cancel_all':
                self.navigation.cancel_all()
            elif kind == 'clear_costmaps':
                self.navigation.clear_costmaps([values[0]])
            elif kind == 'activate':
                self.publish_activation(values[0])
            elif kind == 'schedule':
                reason, summary = values
                plan = '; '.join(f'{item["task"]}({item["target"]}): {sorted(item["robots"])} '
                                 f'{"staged " if any(item["staged"].values()) else ""}'
                                 f'{item["start"]:.0f}-{item["finish"]:.0f}s' for item in summary['assignments'])
                self.get_logger().info(f'sim={now:.2f} allocation ({reason}): est. {summary["makespan"]:.0f}s '
                                       f'remaining -> {plan}')
            elif kind == 'task':
                task_id, state, details = values
                self.get_logger().info(f'sim={now:.2f} task {task_id} ({details["target"]}) {state} '
                                       f'robots={details["robots"]} {details["reason"]}')
            elif kind in ('state', 'note'):
                self.get_logger().info(f'sim={now:.2f} {values[0]}: {values[1]}')

    def tick(self):
        now = self.get_clock().now().nanoseconds*1e-9
        verification = self.verification
        fresh = 0 <= now-verification.get('time', -1e6) < .5
        localized = {robot: fresh and verification.get('localized', {}).get(robot, False) for robot in self.robot_names}
        poses = {robot: (pose['x'], pose['y'], pose['yaw'])
                 for robot, pose in (verification.get('poses', {}) if fresh else {}).items()}
        executor = self.mission
        if executor is not None and now > 0:
            if executor.state == MissionState.WAITING_FOR_READY:
                # A plan may arrive before the map; use the latest geometry.
                executor.geometry, executor.travel = self.geometry or {}, self.travel
            inputs = ExecutorInputs(
                ready=self.geometry is not None and self.navigation.ready(),
                localized=localized, poses=poses,
                traffic_waits=self.navigation.traffic_waits(self.run_id, now),
                navigation={robot: job.status for robot, job in self.navigation.jobs.items()},
                verification=(verification.get('targets', {})
                              if fresh and verification.get('run_id') == self.run_id else {}))
            self.apply(now, executor.step(now, inputs))
        idle_state = 'WAITING_FOR_START' if self.standard_plan else 'WAITING_FOR_PLAN'
        state = executor.state.name if executor else idle_state
        moving = executor.moving_robots if executor else set()
        self.state_pub.publish(String(data=state))
        for robot in self.robot_names:
            locked = robot not in moving or not localized[robot]
            self.locks[robot].publish(Bool(data=locked))
            if locked:
                # Explicit zeros: a Gazebo DiffDrive keeps its last command otherwise.
                self.stops[robot].publish(Twist())
        progress = {'time': now, 'run_id': self.run_id, 'plan_id': (self.plan or {}).get('plan_id'),
                    'state': state, 'localized': localized, 'moving_robots': sorted(moving),
                    **(executor.summary() if executor else {'reason': idle_state.lower().replace('_', ' ')})}
        self.progress_pub.publish(String(data=json.dumps(progress)))
        if executor and state != self.last_state and executor.terminal:
            path = self.evidence.path/f'executor_summary_{self.run_id}.json'
            path.write_text(json.dumps({**progress, 'plan': self.plan}, indent=2)+'\n')
            self.get_logger().info(f'Mission {state}: {executor.reason}; summary in {path}')
        self.last_state = state


def main(args=None):
    rclpy.init(args=args)
    node = ExecutorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.navigation.cancel_all()
            for publisher in node.stops.values():
                publisher.publish(Twist())
        node.evidence.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
