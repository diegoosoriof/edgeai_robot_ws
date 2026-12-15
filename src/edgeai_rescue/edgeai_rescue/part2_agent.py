"""One physical robot's Nav2 client and fail-closed Edge reservation gate."""

import math
import signal
import time
from hashlib import sha256
from pathlib import Path
from queue import Empty, Queue
from threading import Thread

from edgeai_aruco.part1_hardware import cmd_vel_gain

from geometry_msgs.msg import PoseWithCovarianceStamped, Twist

from lifecycle_msgs.srv import GetState

from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import SetInitialPose

from nav_msgs.msg import OccupancyGrid, Odometry, Path as Route

import numpy as np

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time

from sensor_msgs.msg import LaserScan

from std_msgs.msg import Float64, Int64MultiArray

from std_srvs.srv import Empty as Nomotion, Trigger

from tf2_ros import Buffer, TransformException, TransformListener

from .geometry import Pose2D
from .navigation import ActionJobs
from .part2_link import LEASE, RobotLink
from .reservation_clearance import encode_clearance
from .ros_support import LATCHED, pose_message, steady_timer, yaw
from .stage1_handoff import read_stage1
from .stage2_plan import FOOTPRINT
from .traffic import Standstill
from .verification import LocalizedPose


SAMPLE_S = .08
LIVE = ('PENDING', 'ACTIVE')
LOCALIZATION = {'max_tf_age': .5, 'max_pose_age': 2.5, 'max_scan_age': .5,
                'max_xy_variance': .02, 'max_yaw_variance': .10}
LIFECYCLE = ('map_server', 'amcl', 'controller_server', 'planner_server', 'bt_navigator',
             'velocity_smoother', 'collision_monitor')


def stamp_ns(header):
    """Preserve integer identity for both goal and path headers."""
    return header.stamp.sec * 1_000_000_000 + header.stamp.nanosec


def map_matches(message, grid):
    """Require the map Nav2 actually sees to match the verified Edge download."""
    info = message.info
    origin = info.origin
    try:
        return (message.header.frame_id == 'map' and (info.height, info.width) == grid.data.shape
                and math.isclose(grid.resolution, info.resolution, rel_tol=1e-6)
                and math.hypot(origin.position.x - grid.origin.x, origin.position.y - grid.origin.y) < 1e-5
                and abs(math.remainder(yaw(origin.orientation) - grid.origin.yaw, math.tau)) < 1e-5
                and np.array_equal(grid.data.ravel(), message.data))
    except ValueError:
        return False


def valid_twist(msg):
    """Allow only the differential-drive envelope configured in the hardware launcher."""
    return (-.150001 <= msg.linear.x <= .200001 and abs(msg.angular.z) <= .600001
            and msg.linear.y == msg.linear.z == msg.angular.x == msg.angular.y == 0.)


class ReservedGoals(ActionJobs):
    """Keep the Nav2 action alive across yields, retire it on withdrawal or shutdown."""

    def __init__(self, node, robot, client, tree, grid):
        """Bind this domain to a single Nav2 server and reserved behavior tree."""
        super().__init__(node)
        self.robot, self.client, self.tree, self.grid = robot, client, tree, grid
        self.goal = self.route = None
        self.last_id = self.last_route = 0
        self.granted = False
        self.deadline = 0.
        self.running = False
        self.permission = node.create_publisher(Int64MultiArray, '/traffic_permission', 1)

    @property
    def job(self):
        """Return the single active or unacknowledged goal."""
        return self.jobs.get(self.robot)

    @property
    def live(self):
        """Return whether the action may still need cancellation."""
        return self.job is not None and self.job.status in LIVE

    @property
    def active(self):
        """Return whether Nav2 has accepted this non-canceled goal."""
        return self.live and self.job.status == 'ACTIVE' and not self.job.cancel_requested

    def state(self):
        """Keep terminal results visible until Edge explicitly retires the goal."""
        return {'goal_id': self.last_id if self.goal else None, 'status': self.job.status if self.job else 'IDLE',
                'route': self.route if self.active else None}

    def permit(self, granted=False, cursor=0):
        """Publish the same route-bound permission and resume cursor as the simulation arbiter."""
        self.granted = bool(self.active and self.route and granted)
        if self.route:
            route = self.route['id']
            self.permission.publish(Int64MultiArray(data=[route if self.granted else -route, cursor]))

    def clear_route(self):
        """Invalidate the last permission before changing the route."""
        self.permit()
        self.route = None

    def withdraw(self):
        """Cancel the eventual handle even when a withdrawal precedes acceptance."""
        self.clear_route()
        if self.live:
            if not self.job.cancel_requested:
                self.cancel(self.robot)
        else:
            self.goal = None
            self.jobs.clear()

    def on_path(self, msg):
        """Bind BT path advertisements to the current NavigateToPose stamp, including replans."""
        if not msg.poses or not self.live or self.job.cancel_requested:
            self.clear_route()
            return
        if stamp_ns(msg.poses[0].header) != self.last_id:
            self.clear_route()
            return
        route_id = stamp_ns(msg.header)
        if msg.header.frame_id != 'map' or route_id <= 0 or len(msg.poses) > 4096:
            raise ValueError('Invalid map route')
        points = []
        for point in msg.poses:
            pose = point.pose
            if (point.header.frame_id not in ('', 'map') or not math.isfinite(pose.position.x)
                    or not math.isfinite(pose.position.y)):
                raise ValueError('Invalid waypoint')
            points.append([pose.position.x, pose.position.y, yaw(pose.orientation)])
        route = {'id': route_id, 'goal_id': self.last_id, 'poses': points}
        if self.route == route:
            return  # A repeated advertisement must not interrupt a valid permit.
        if route_id <= self.last_route:
            raise ValueError('Conflicting or replayed route ID')
        self.clear_route()
        self.last_route = route_id
        self.route = route

    def dispatch(self, goal):
        """Send one pose through the reserved navigation tree. No direct recovery commands."""
        key, pose, label = goal['id'], goal['pose'], goal['target_id']
        if (type(key) is not int or not self.last_id < key < (2**31)*1_000_000_000
                or not isinstance(label, str) or not label or not isinstance(pose, list) or len(pose) != 3
                or not all(type(v) in (float, int) and math.isfinite(v) for v in pose)
                or not self.grid.pose_is_free(Pose2D(*pose), FOOTPRINT, padding=.015)):
            raise ValueError('Invalid, blocked or replayed Edge goal')
        request = NavigateToPose.Goal()
        request.pose = pose_message(pose, Time(nanoseconds=key).to_msg())
        request.behavior_tree = self.tree
        self.last_id, self.goal = key, goal
        self.jobs[self.robot] = self.send(self.client, request)
        self.node.get_logger().info(f'Nav2 goal {key} for {label}')

    def apply(self, reply, sampled, now, ready):
        """Accept exactly one response to the outstanding sample. A stale reply cannot extend a lease."""
        mode, goal, permit = reply['mode'], reply['goal'], reply['permit']
        if mode == 'STOP':
            raise RuntimeError('Edge stopped the mission')
        if not 0 <= now - sampled < LEASE or (self.running and now >= self.deadline):
            raise RuntimeError('Expired Edge response')
        if mode == 'WAIT' and not self.running and goal is None and permit is None:
            return
        if mode != 'RUN' or not ready:
            raise RuntimeError('Edge or localization is not ready')
        self.running, self.deadline = True, sampled + LEASE
        if goal is None:
            self.withdraw()
            return
        if self.goal is None:
            self.dispatch(goal)
        elif self.goal != goal or self.job.cancel_requested:
            raise ValueError('Edge must retire the previous goal before dispatch')
        if not self.active or self.route is None or permit is None or permit['route_id'] != self.route['id']:
            self.permit()
            return
        cursor = permit['first_pose']
        if (type(permit['route_id']) is not int or type(permit['granted']) is not bool
                or type(cursor) is not int or not 0 <= cursor < len(self.route['poses'])):
            raise ValueError('Invalid route permission')
        self.permit(permit['granted'], cursor)


class Part2Agent(Node):
    """Single-threaded ROS callbacks plus one independent blocking SSH worker."""

    def __init__(self):
        """Create only agent-owned ROS endpoints in this robot's domain."""
        super().__init__('part2_agent')

        def param(key):
            value = self.declare_parameter(key, '').value
            if not value:
                raise ValueError(f'Provide {key} through part2_robot.launch.py')
            return value

        self.robot, self.odom_frame, self.base = param('robot_id'), param('odom_frame'), param('base_frame')
        self.cmd_vel_gain = cmd_vel_gain()
        self.get_logger().info(f'{self.robot} expects a /cmd_vel driver gain of {self.cmd_vel_gain:g}')
        run, revision = param('run_id'), param('map_revision')
        submission = Path(param('map_yaml')).parent
        self.grid, frozen = read_stage1(submission)
        digest = sha256((submission.parent / 'frozen.sha256').read_bytes()).hexdigest()
        self.prior = frozen['robots'][self.robot]['pose']
        if frozen['frame_id'] != 'map' or revision != frozen['map_revision'] or not self.prior:
            raise ValueError('Wrong map revision, frame or unavailable robot')
        self.tf = Buffer(node=self)
        self.listener = TransformListener(self.tf, self)
        self.motion = Standstill()
        self.odom = self.amcl = self.scan = self.costmap = self.fault = None
        self.map_ok = False
        self.waiting_for = self.previous_reason = ''
        self.last_cmd = self.next_sample = self.unlocked_ns = 0
        self.client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.goals = ReservedGoals(self, self.robot, self.client, param('bt_xml'), self.grid)
        self.vel = self.create_publisher(Twist, param('cmd_vel_topic'), 1)
        self.nav_odom = self.create_publisher(Odometry, '/rescue/nav_odom', 1)
        if self.vel.topic_name == '/rescue/nav_cmd_vel':
            raise ValueError('Collision monitor input and gated output must use distinct topics')
        self.still = self.create_publisher(Float64, '/traffic_stopped_seconds', 1)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, LATCHED)
        self.create_subscription(OccupancyGrid, '/global_costmap/costmap',
                                 lambda m: setattr(self, 'costmap', m), LATCHED)
        self.create_subscription(Route, '/traffic_path', self.on_route, LATCHED)
        self.create_subscription(Twist, '/rescue/nav_cmd_vel', self.on_velocity, 1)
        self.create_subscription(Odometry, param('odom_topic'), self.on_odom, qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', lambda m: setattr(self, 'amcl', m),
                                 qos_profile_sensor_data)
        self.create_subscription(LaserScan, param('scan_topic'), lambda m: setattr(self, 'scan', m),
                                 qos_profile_sensor_data)
        self.create_service(Trigger, '/rescue/stop', self.on_stop)
        self.nomotion = self.create_client(Nomotion, '/request_nomotion_update')
        self.seed = self.create_client(SetInitialPose, '/set_initial_pose')
        self.lifecycle = {key: self.create_client(GetState, f'/{key}/get_state') for key in LIFECYCLE}
        self.pending, self.active = {}, {}
        self.outstanding = False
        self.requests, self.responses = Queue(maxsize=1), Queue(maxsize=1)
        self.link = RobotLink(param('edge_ssh'), self.robot, run, revision, submission_sha256=digest)
        self.worker = Thread(target=self.exchange, name='part2-edge', daemon=True)
        self.worker.start()
        self.started_ns = self.get_clock().now().nanoseconds
        steady_timer(self, .3, self.refresh)
        steady_timer(self, .02, self.tick)

    def exchange(self):
        """Never block the ROS executor on networking. Only the timer samples and applies replies."""
        while True:
            sample = self.requests.get()
            if sample is None:
                return
            sampled, state = sample
            try:
                reply = self.link.exchange(state)
            except Exception as exc:
                self.responses.put((sampled, exc))
                return
            self.responses.put((sampled, reply))

    def refresh(self):
        """Track Nav2 lifecycle readiness and ask for fresh AMCL estimates during standstill."""
        for key, client in self.lifecycle.items():
            pending = self.pending.get(key)
            if client.service_is_ready() and (pending is None or pending.done()):
                self.pending[key] = client.call_async(GetState.Request())
                self.pending[key].add_done_callback(lambda future, name=key: self.on_lifecycle(name, future))
        if 'seed' not in self.pending:
            if (self.map_ok and self.odom and self.seed.service_is_ready()
                    and 0 <= self.get_clock().now().nanoseconds - self.odom[0] <= 350_000_000
                    and time.monotonic() - self.active.get('amcl', -math.inf) < 1):
                request = SetInitialPose.Request()
                request.pose.header.frame_id = 'map'
                # The map seed is stationary. Stamp it at the latest observed odom
                # sample instead of asking the TF buffer to extrapolate to wall time.
                request.pose.header.stamp = Time(nanoseconds=self.odom[0]).to_msg()
                values = [self.prior[k] for k in ('x', 'y', 'yaw')]
                request.pose.pose.pose = pose_message(values, request.pose.header.stamp).pose
                request.pose.pose.covariance[0] = request.pose.pose.covariance[7] = .0025
                request.pose.pose.covariance[35] = .01
                self.pending['seed'] = self.seed.call_async(request)
            return
        pending = self.pending.get('nomotion')
        if self.nomotion.service_is_ready() and (pending is None or pending.done()):
            self.pending['nomotion'] = self.nomotion.call_async(Nomotion.Request())

    def on_lifecycle(self, name, future):
        """Expire each lifecycle observation when polling fails."""
        try:
            active = future.result().current_state.id == 3
        except Exception:
            active = False
        self.active[name] = time.monotonic() if active else -math.inf

    def on_map(self, msg):
        """Disallow a silent change of map during execution."""
        self.map_ok = map_matches(msg, self.grid)
        if not self.map_ok:
            self.stop('Nav2 /map does not match the frozen map')

    def on_route(self, msg):
        """Lock the output until a permit for this exact path arrives."""
        try:
            self.goals.on_path(msg)
        except (ValueError, OverflowError) as exc:
            self.stop(str(exc))
        if not self.goals.granted:
            self.lock()

    def on_odom(self, msg):
        """Capture every speed sample, including motion between consecutive SSH reports."""
        pose, twist = msg.pose.pose, msg.twist.twist
        try:
            heading = yaw(pose.orientation)
        except ValueError:
            heading = math.nan
        xyh = (pose.position.x, pose.position.y, heading)
        linear, angular = math.hypot(twist.linear.x, twist.linear.y), abs(twist.angular.z)
        stamp = stamp_ns(msg.header)
        if (msg.header.frame_id != self.odom_frame or not all(map(math.isfinite, (*xyh, linear, angular)))
                or (self.odom and stamp < self.odom[0])
                or not 0 <= self.get_clock().now().nanoseconds - stamp <= 350_000_000):
            self.odom = None
            self.motion = Standstill()
            return
        self.motion.observe(stamp / 1e9, xyh, linear, angular)
        self.odom = stamp, linear, angular
        # Nav2 requests reliable odometry even if the driver publishes best effort.
        self.nav_odom.publish(msg)

    def estimate(self, now_ns):
        """Use map TF for motion and AMCL covariance for uncertainty. Reject stale or unrelated input."""
        self.waiting_for = 'the frozen map on /map'
        if not self.map_ok:
            return None
        self.waiting_for = f'fresh odometry in {self.odom_frame}'
        if not self.odom or not self.started_ns <= self.odom[0] <= now_ns or now_ns - self.odom[0] > 350_000_000:
            return None
        self.waiting_for = 'a valid laser scan'
        if self.scan is None or not self.scan.header.frame_id or not self.scan.ranges:
            return None
        self.waiting_for = 'AMCL initialization from the Part 1 pose'
        seed = self.pending.get('seed')
        if (seed is None or not seed.done() or seed.exception() is not None
                or self.amcl is None or self.amcl.header.frame_id != 'map'):
            return None
        self.waiting_for = 'the driver velocity subscriber'
        if not self.vel.get_subscription_count():
            return None
        self.waiting_for = 'the NavigateToPose action server'
        if not self.client.server_is_ready():
            return None
        for key in LIFECYCLE:
            if time.monotonic() - self.active.get(key, -math.inf) > 1.:
                self.waiting_for = f'{key} lifecycle ACTIVE'
                return None
        self.waiting_for = f'fresh map to {self.base} TF, scan and AMCL with low covariance'
        try:
            tr = self.tf.lookup_transform('map', self.base, Time())
            stamps = [stamp_ns(m.header) for m in (tr, self.amcl, self.scan)]
            if min(stamps) < self.started_ns or max(stamps) > now_ns:
                return None
            cov = self.amcl.pose.covariance
            amcl = self.amcl.pose.pose
            if not all(map(math.isfinite, (*cov, amcl.position.x, amcl.position.y, yaw(amcl.orientation)))):
                return None
            mean = (cov[0] + cov[7])/2
            radius = math.hypot((cov[0] - cov[7])/2, cov[1])
            if mean - radius < -1e-10:
                return None
            point = tr.transform.translation
            pose = Pose2D(point.x, point.y, yaw(tr.transform.rotation))
            observation = LocalizedPose(pose, *(s / 1e9 for s in stamps), mean + radius, cov[35])
            if observation.valid(now_ns / 1e9, LOCALIZATION):
                self.waiting_for = ''
                return [pose.x, pose.y, pose.yaw]
        except (ValueError, TransformException):
            pass
        return None

    def lock(self):
        """Close the command gate and explicitly publish standstill."""
        self.unlocked_ns = 0
        self.vel.publish(Twist())

    def on_velocity(self, cmd, info):
        """Forward each newly measured collision-monitor output at most once while permitted."""
        now, wall = self.get_clock().now().nanoseconds, time.monotonic()
        stamp = info['source_timestamp'] if isinstance(info, dict) else info.source_timestamp
        if (self.fault is not None or not self.goals.granted or not self.goals.active or wall >= self.goals.deadline
                or not self.unlocked_ns or not self.unlocked_ns <= stamp <= now or now - stamp > 200_000_000
                or self.estimate(now) is None):
            self.vel.publish(Twist())
            return
        if not valid_twist(cmd):
            self.stop('Invalid or over-limit Nav2 velocity')
            return
        # Keep Nav2, collision checks, odometry and Edge reservations in SI.
        # Compensate exactly once, after the grant, freshness and speed checks.
        output = Twist()
        output.linear.x = cmd.linear.x / self.cmd_vel_gain
        output.angular.z = cmd.angular.z / self.cmd_vel_gain
        self.last_cmd = wall
        self.vel.publish(output)

    def on_stop(self, request, response):
        """Stop the mission from this robot even if Edge is unavailable."""
        self.stop('Local stop requested')
        response.success, response.message = True, 'Stopped. Start a new session to rearm.'
        return response

    def stop(self, reason):
        """Latch stop, close the output immediately and retire any Nav2 request."""
        self.lock()
        if self.fault is None:
            self.fault = reason
            self.get_logger().warning(reason)
            self.goals.withdraw()

    def telemetry(self, now, pose, stopped):
        """Include recent costmap evidence for optional reservation priority swaps."""
        stamp, linear, angular = self.odom if pose else (now, 0., 0.)
        clearance = encode_clearance(self.costmap, pose, now) if pose and self.costmap else None
        return {'ready': pose is not None, 'stamp_ns': stamp, 'pose': pose, 'linear': linear,
                'angular': angular, 'stopped_s': stopped, 'clearance': clearance, **self.goals.state()}

    def tick(self):
        """Guard the local velocity output independently of network and action callbacks."""
        if self.fault is not None:
            self.lock()
            return
        wall, now = time.monotonic(), self.get_clock().now().nanoseconds
        pose = self.estimate(now)
        stopped = self.motion.duration(now / 1e9) if pose else -1.
        self.still.publish(Float64(data=stopped))
        if self.goals.running and (wall >= self.goals.deadline or pose is None):
            self.stop(f'Lost {self.waiting_for}' if pose is None else 'Edge lease expired')
            return
        if self.waiting_for != self.previous_reason:
            detail = f'waiting for {self.waiting_for}' if self.waiting_for else 'ready for Edge'
            self.get_logger().info(f'{self.robot} {detail}')
            self.previous_reason = self.waiting_for
        if self.outstanding:
            try:
                sampled, reply = self.responses.get_nowait()
            except Empty:
                pass
            else:
                self.outstanding = False
                if isinstance(reply, Exception):
                    self.stop(f'Edge link failed: {reply}')
                    return
                try:
                    self.goals.apply(reply, sampled, wall, pose is not None)
                except (KeyError, TypeError, ValueError, RuntimeError, OverflowError) as exc:
                    self.stop(str(exc))
                    return
        if self.goals.active and self.goals.granted:
            if not self.unlocked_ns:
                self.unlocked_ns = now
            if wall - self.last_cmd >= .2:
                self.vel.publish(Twist())
        else:
            self.lock()
        if not self.outstanding and wall >= self.next_sample:
            state = self.telemetry(now, pose, stopped)
            self.requests.put_nowait((wall, state))
            self.next_sample, self.outstanding = wall + SAMPLE_S, True

    def destroy_node(self):
        """Shut down the SSH worker before destroying the ROS node."""
        self.link.close()
        if self.worker.is_alive() and self.requests.empty():
            self.requests.put_nowait(None)
        self.worker.join(timeout=1.)
        return super().destroy_node()


def main(args=None):
    """Keep ROS alive long enough to cancel after a local stop, SIGINT, SIGTERM or link failure."""
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    handlers = {}
    stopping = False

    def request_shutdown(*_):
        nonlocal stopping
        stopping = True

    try:
        node = Part2Agent()
        for sig in (signal.SIGINT, signal.SIGTERM):
            handlers[sig] = signal.signal(sig, request_shutdown)
        while rclpy.ok() and node.fault is None and not stopping:
            rclpy.spin_once(node, timeout_sec=.05)
    finally:
        if node is not None:
            if rclpy.ok():
                node.stop('Robot agent shutting down')
                deadline = time.monotonic() + 1.
                while node.goals.live and time.monotonic() < deadline:
                    rclpy.spin_once(node, timeout_sec=.02)
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        for sig, previous in handlers.items():
            signal.signal(sig, previous)
