"""Asynchronous Nav2 action/lifecycle transport for the mission FSM."""

from collections import deque
from dataclasses import dataclass
import json
import math
import time

from action_msgs.msg import GoalStatus
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import BackUp, ComputePathToPose, NavigateToPose, Spin
from nav2_msgs.srv import ClearEntireCostmap, GetCostmap
import numpy as np
from rclpy.action import ActionClient
from rclpy.time import Time
from std_msgs.msg import String

from .geometry import OccupancyGrid, shift_pose, validate_goals
from .ros_support import LATCHED, pose_message, steady_timer, yaw


@dataclass
class Job:
    status: str = 'PENDING'
    handle: object = None
    result: object = None
    cancel_requested: bool = False
    goal_stamp: int = 0


class ActionJobs:
    """Track action acceptance, cancellation and terminal results in both robot runtimes."""

    def __init__(self, node):
        self.node = node
        self.jobs = {}

    def send(self, client, goal, feedback_callback=None):
        job = Job()
        if not client.server_is_ready():
            job.status = 'FAILED'
            return job
        future = client.send_goal_async(goal, feedback_callback=feedback_callback)
        future.add_done_callback(lambda done: self.accepted(job, done))
        return job

    def accepted(self, job, future):
        try:
            job.handle = future.result()
            if not job.handle.accepted:
                job.status = 'REJECTED'
                return
            job.status = 'ACTIVE'
            result = job.handle.get_result_async()
            result.add_done_callback(lambda done: self.finished(job, done))
            if job.cancel_requested:
                job.handle.cancel_goal_async()
        except Exception as error:
            job.status = 'FAILED'
            self.node.get_logger().error(f'Nav2 goal request failed: {error}')

    def finished(self, job, future):
        try:
            response = future.result()
            job.result = response.result
            job.status = ('SUCCEEDED' if response.status == GoalStatus.STATUS_SUCCEEDED
                          and getattr(response.result, 'error_code', 0) == 0
                          else 'CANCELED' if response.status == GoalStatus.STATUS_CANCELED else 'FAILED')
            if job.status == 'FAILED':
                self.node.get_logger().warning(f'Nav2 action failed: {getattr(job.result, "error_msg", "")}')
        except Exception as error:
            job.status = 'FAILED'
            self.node.get_logger().error(f'Nav2 result failed: {error}')

    def cancel(self, robot):
        """Cancel one robot's navigation job, leaving the others running."""
        job = self.jobs.get(robot)
        if job is not None:
            job.cancel_requested = True
            if job.handle and job.status == 'ACTIVE':
                job.handle.cancel_goal_async()


class Navigation(ActionJobs):
    def __init__(self, node, config, footprint, control_offset, *, traffic=False):
        super().__init__(node)
        self.config, self.footprint = config, footprint
        self.control_offset = control_offset
        self.clients, self.planners, self.spinners, self.costmaps = {}, {}, {}, {}
        self.backups = {}
        self.clear_clients, self.lifecycle, self.lifecycle_states, self.lifecycle_pending = {}, {}, {}, {}
        self.plan_jobs, self.clear_futures = {}, []
        self.goal_stamps = {}
        self.traffic_reports = deque(maxlen=4)
        if traffic:
            node.create_subscription(String, '/rescue/traffic', self.on_traffic, LATCHED)
        self.selection_failed = False
        self.selected_robots = ()
        self.pending_selection = None
        self.generation = 0
        for robot in config['robots']:
            self.clients[robot] = ActionClient(node, NavigateToPose, f'/{robot}/navigate_to_pose')
            self.planners[robot] = ActionClient(node, ComputePathToPose, f'/{robot}/compute_path_to_pose')
            self.spinners[robot] = ActionClient(node, Spin, f'/{robot}/spin')
            self.backups[robot] = ActionClient(node, BackUp, f'/{robot}/backup')
            self.costmaps[robot] = node.create_client(GetCostmap, f'/{robot}/global_costmap/get_costmap')
            for area in ('global', 'local'):
                topic = f'/{robot}/{area}_costmap/clear_entirely_{area}_costmap'
                self.clear_clients[topic] = node.create_client(ClearEntireCostmap, topic)
            for name in ('amcl', 'planner_server', 'controller_server', 'behavior_server', 'bt_navigator', 'collision_monitor'):
                service = f'/{robot}/{name}/get_state'
                self.lifecycle[service] = node.create_client(GetState, service)
        self.lifecycle['/map_server/get_state'] = node.create_client(GetState, '/map_server/get_state')
        self.timer = steady_timer(node, .8, self.poll_lifecycle)
        self.selection_timer = steady_timer(node, .1, self.advance_selection)

    def on_traffic(self, message):
        try:
            report = json.loads(message.data)
            stamp = report['time']
            if not math.isfinite(stamp) or not isinstance(report['robots'], dict):
                return
            previous = self.traffic_reports[0][0] if self.traffic_reports else {}
            if report['run_id'] != previous.get('run_id'):
                self.traffic_reports.clear()
            elif stamp <= previous['time']:
                return
            self.traffic_reports.appendleft((report, time.monotonic()))
        except (KeyError, TypeError, ValueError):
            return

    def traffic_fresh(self, run_id, now):
        return self._fresh_traffic(run_id, now) is not None

    def _fresh_traffic(self, run_id, now):
        wall = time.monotonic()
        # A domain's copy of /clock and the arbiter report arrive independently.
        return next((report for report, received in self.traffic_reports
                     if run_id and report['run_id'] == run_id
                     and 0 <= now - report['time'] < .5 and wall - received < .75), None)

    def traffic_waits(self, run_id, now):
        report = self._fresh_traffic(run_id, now)
        if report is None:
            return set()
        return {
            robot for robot, job in self.jobs.items()
            if job.status == 'ACTIVE' and not job.cancel_requested and job.goal_stamp > 0
            and (state := report['robots'].get(robot, {})).get('goal_stamp') == job.goal_stamp
            and state.get('state') in ('yielding', 'blocked', 'clearing')
        }

    def poll_lifecycle(self):
        for service, client in self.lifecycle.items():
            old = self.lifecycle_pending.get(service)
            if client.service_is_ready() and (old is None or old.done()):
                future = client.call_async(GetState.Request())
                self.lifecycle_pending[service] = future
                future.add_done_callback(lambda done, key=service: self.record_state(key, done))

    def record_state(self, key, future):
        try:
            self.lifecycle_states[key] = future.result().current_state.id
        except Exception:
            self.lifecycle_states[key] = 0

    def ready(self):
        return (all(self.lifecycle_states.get(service) == 3 for service in self.lifecycle)
                and all(client.server_is_ready() for client in self.clients.values())
                and all(client.server_is_ready() for client in self.planners.values())
                and all(client.server_is_ready() for client in self.spinners.values())
                and all(client.server_is_ready() for client in self.backups.values())
                and all(client.service_is_ready() for client in self.costmaps.values()))

    def navigate(self, robot, target):
        goal = NavigateToPose.Goal()
        values = shift_pose(self.config['targets'][target]['goals'][robot], self.control_offset)
        goal.pose = pose_message(values, self.node.get_clock().now().to_msg())
        self.jobs[robot] = self.send(self.clients[robot], goal)

    def navigate_pose(self, robot, values, feedback_callback=None):
        """NavigateToPose to a map-frame [x, y, yaw] given for base_footprint."""
        goal = NavigateToPose.Goal()
        stamp = max(self.node.get_clock().now().nanoseconds, self.goal_stamps.get(robot, 0) + 1)
        self.goal_stamps[robot] = stamp
        goal.pose = pose_message(shift_pose(values, self.control_offset), Time(nanoseconds=stamp).to_msg())
        job = self.send(self.clients[robot], goal, feedback_callback=feedback_callback)
        job.goal_stamp = stamp
        self.jobs[robot] = job
        return job

    def backup(self, robot, distance, speed=.1):
        goal = BackUp.Goal()
        goal.target.x = float(distance)
        goal.speed = float(speed)
        goal.time_allowance.sec = int(distance/speed)+6
        job = self.send(self.backups[robot], goal)
        self.jobs[robot] = job
        return job

    def spin(self, robot):
        goal = Spin.Goal()
        goal.target_yaw = float(self.config['initial_scan_angle'])
        goal.time_allowance.sec = 15
        self.jobs[robot] = self.send(self.spinners[robot], goal)

    def depart_s1(self, robot):
        goal = BackUp.Goal()
        goal.target.x = float(self.config.get('s1_departure_distance', .4))
        goal.speed = .1
        goal.time_allowance.sec = 10
        self.jobs[robot] = self.send(self.backups[robot], goal)

    def select(self, goals, static_map):
        self.generation += 1
        self.selection_failed = False
        self.selected_robots = tuple(goals)
        self.plan_jobs = {}
        try:
            if static_map is None:
                raise ValueError('Shared occupancy map has not arrived')
            for target in dict.fromkeys(goals.values()):
                validate_goals(self.config['targets'][target], static_map, self.footprint)
            # Refresh only the costmaps of robots about to receive a new goal.
            self.clear_costmaps(self.selected_robots)
            self.pending_selection = (goals, self.generation, self.node.get_clock().now().nanoseconds*1e-9)
        except ValueError as error:
            self.selection_failed = True
            self.node.get_logger().warning(str(error))

    def advance_selection(self):
        if self.pending_selection is None:
            return
        goals, generation, started = self.pending_selection
        if generation != self.generation:
            self.pending_selection = None
            return
        if (self.node.get_clock().now().nanoseconds*1e-9-started < .6
                or len(self.clear_futures) != 2*len(goals)
                or not all(future.done() for future in self.clear_futures)):
            return
        self.pending_selection = None
        if any(future.exception() for future in self.clear_futures):
            self.selection_failed = True
            return
        for robot, target in goals.items():
            if not self.costmaps[robot].service_is_ready():
                self.selection_failed = True
                return
            future = self.costmaps[robot].call_async(GetCostmap.Request())
            future.add_done_callback(
                lambda done, name=robot, zone=target: self.costmap_ready(zone, name, generation, done))

    def costmap_ready(self, target, robot, generation, future):
        if generation != self.generation or self.selection_failed:
            return
        try:
            costmap = future.result().map
            metadata = costmap.metadata
            data = np.asarray(costmap.data, dtype='uint8').reshape(metadata.size_y, metadata.size_x)
            origin = metadata.origin
            grid = OccupancyGrid(data, metadata.resolution,
                                 (origin.position.x, origin.position.y, yaw(origin.orientation)),
                                 blocked_at=254, unknown=255)
            # A peer can already occupy its own slot. Check this robot's goal
            # against the live costmap and check slot separation on the static map.
            validate_goals({**self.config['targets'][target], 'robots': [robot]}, grid, self.footprint)
            goal = ComputePathToPose.Goal()
            values = shift_pose(self.config['targets'][target]['goals'][robot], self.control_offset)
            goal.goal = pose_message(values, self.node.get_clock().now().to_msg())
            goal.planner_id, goal.use_start = 'GridBased', False
            self.plan_jobs[robot] = self.send(self.planners[robot], goal)
        except Exception as error:
            self.selection_failed = True
            self.node.get_logger().warning(f'Costmap goal validation failed: {error}')

    def selection_status(self):
        if self.selection_failed or any(job.status in ('REJECTED', 'FAILED', 'CANCELED')
                                       for job in self.plan_jobs.values()):
            return False
        if self.selected_robots and all(
            robot in self.plan_jobs and self.plan_jobs[robot].status == 'SUCCEEDED'
            and self.plan_jobs[robot].result.path.poses for robot in self.selected_robots
        ):
            return True
        return None

    def cancel_all(self):
        self.generation += 1
        for job in list(self.jobs.values())+list(self.plan_jobs.values()):
            job.cancel_requested = True
            if job.handle and job.status == 'ACTIVE':
                job.handle.cancel_goal_async()

    def clear_costmaps(self, robots=None):
        robots = self.config['robots'] if robots is None else robots
        self.clear_futures = []
        for topic, client in self.clear_clients.items():
            if topic.split('/')[1] in robots and client.service_is_ready():
                self.clear_futures.append(client.call_async(ClearEntireCostmap.Request()))

    def recovered(self):
        jobs = list(self.jobs.values())+list(self.plan_jobs.values())
        return (all(job.status not in ('PENDING', 'ACTIVE') for job in jobs)
                and len(self.clear_futures) == len(self.clear_clients)
                and all(future.done() and future.exception() is None for future in self.clear_futures))
