"""Execute a structured mission plan with N robots. ROS calls are emitted as effects.

Task life cycle::

    PENDING --first robot leaves--> DISPATCHED --prerequisites done--> ACTIVE --verifier--> COMPLETED
       ^                                 |                                 |
       +------ navigation failure -------+---------------------------------+   (retry, maybe other robot)
    FAILED (attempts or hold wait exhausted)   INFEASIBLE (no reachable assignment / failed prerequisite)
    INTERRUPTED (mission stopped before task completion)

Robot life cycle::

    IDLE -> TO_STAGING -> STAGED -> TO_SLOT -> IN_SLOT -> (task completed) -> DEPARTING -> IDLE
            (prerequisites pending)  ^ prerequisites done
    IDLE -> TO_SLOT (prerequisites already done)

A robot whose task still has running prerequisites waits at a staging pose
outside the rescue radius and enters as soon as they complete, so no rescue
zone is occupied out of order. The allocation is recomputed (``scheduler``)
whenever a task completes or fails; tasks already dispatched keep their robots.
"""

from dataclasses import dataclass, field
from enum import Enum, auto
import math

from .geometry import staging_poses, target_slots, validate_goals
from .scheduler import RobotSpec, TaskSpec, TravelModel, plan_schedule, slot_assignments


class MissionState(Enum):
    WAITING_FOR_READY = auto()
    EXECUTING = auto()
    COMPLETED = auto()
    FAILED = auto()
    STOPPED = auto()


class TaskState(Enum):
    PENDING = auto()
    DISPATCHED = auto()
    ACTIVE = auto()
    COMPLETED = auto()
    FAILED = auto()
    INFEASIBLE = auto()
    INTERRUPTED = auto()


class RobotState(Enum):
    IDLE = auto()
    DEPARTING = auto()
    TO_STAGING = auto()
    STAGED = auto()
    WAITING_FOR_SLOT = auto()
    TO_SLOT = auto()
    IN_SLOT = auto()
    DISABLED = auto()


OPEN = (TaskState.PENDING, TaskState.DISPATCHED, TaskState.ACTIVE)
COMMITTED = (TaskState.DISPATCHED, TaskState.ACTIVE)
MOVING = (RobotState.DEPARTING, RobotState.TO_STAGING, RobotState.TO_SLOT)
NAV_FAILURES = ('FAILED', 'CANCELED', 'REJECTED')

DEFAULTS = {
    'time_budget': 0., 'ready_timeout': 90., 'navigation_timeout': 150., 'position_timeout': 6.,
    'hold_grace': 20., 'departure_timeout': 20.,
    'departure_distance': .4, 'retry_wait': 0., 'max_task_attempts': 3,
    'max_robot_failures': 3, 'planning_time': 1.,
}
MODEL_DEFAULTS = {'staging_margin': .3, 'nominal_speed': .25, 'leg_overhead': 4.}


def prepare_mission_model(targets, grid, footprint, settings, *, on_staging_error=None):
    """Build executor geometry and precompute travel estimates for its poses.

    A wrapper can opt into the direct staging fallback by supplying a warning
    callback. Otherwise a staging error prevents the mission model from loading.
    """
    margin = settings['staging_margin']
    geometry = {}
    for name, target in targets.items():
        slots = target_slots(target)
        if grid is not None and footprint is not None:
            goals = dict(enumerate(slots))
            validate_goals({**target, 'robots': list(goals), 'goals': goals}, grid, footprint)
        try:
            staging = staging_poses(target, grid, footprint, margin)
        except ValueError as error:
            if on_staging_error is None:
                raise
            on_staging_error(error)
            staging = staging_poses(target, margin=margin)
        geometry[name] = {'slots': slots, 'staging': staging,
                          'radius': float(target['radius']), 'hold': float(target['hold_seconds'])}
    travel = TravelModel(grid, settings['nominal_speed'], settings['leg_overhead'])
    travel.prepare([pose for item in geometry.values() for pose in item['slots'] + item['staging']])
    return geometry, travel


@dataclass
class ExecutorInputs:
    ready: bool = False
    localized: dict = field(default_factory=dict)     # robot -> bool
    poses: dict = field(default_factory=dict)         # robot -> (x, y, yaw)
    navigation: dict = field(default_factory=dict)    # robot -> status of its latest Nav2 job
    verification: dict = field(default_factory=dict)  # target -> verifier check
    traffic_waits: set = field(default_factory=set)   # robots held on their current navigation goals


@dataclass
class TaskRecord:
    id: str
    target: str
    kind: str
    depends_on: list
    priority: int
    marker_id: object = None
    state: TaskState = TaskState.PENDING
    robots: dict = field(default_factory=dict)        # committed robot -> slot index
    attempts: int = 0
    retry_at: float = 0.
    failed_legs: dict = field(default_factory=dict)
    reason: str = ''
    dispatched_at: float = None
    activated_at: float = None
    completed_at: float = None
    finished_at: float = None
    participants: list = field(default_factory=list)  # robots that completed it


@dataclass
class RobotRecord:
    name: str
    state: RobotState = RobotState.IDLE
    task: str = None
    slot: int = None
    since: float = 0.
    failures: int = 0
    queue: list = field(default_factory=list)
    outside_since: float = None


class MissionExecutor:
    def __init__(self, plan, geometry, robots, travel, settings=None, start_poses=None):
        """``plan``: validated plan (mission_plan.validate_plan).

        ``geometry``: target -> {'slots', 'staging', 'radius', 'hold'}.
        ``robots``: robot names. ``travel``: scheduler.TravelModel.
        """
        self.settings = {**DEFAULTS, **(settings or {})}
        for key in ('ready_timeout', 'navigation_timeout', 'position_timeout', 'hold_grace', 'departure_timeout'):
            value = self.settings[key]
            if type(value) not in (int, float) or not math.isfinite(value) or value <= 0.:
                raise ValueError(f'{key} must be finite and positive')
        for key in ('max_task_attempts', 'max_robot_failures'):
            if type(self.settings[key]) is not int or self.settings[key] < 1:
                raise ValueError(f'{key} must be a positive integer')
        retry_wait = self.settings['retry_wait']
        if type(retry_wait) not in (int, float) or not math.isfinite(retry_wait) or retry_wait < 0.:
            raise ValueError('retry_wait must be finite and nonnegative')
        self.geometry, self.travel = geometry, travel
        self.start_poses = dict(start_poses or {})
        self.robots = {name: RobotRecord(name) for name in robots}
        self.tasks = {}
        for item in plan['tasks']:
            self.tasks[item['id']] = TaskRecord(item['id'], item['target'], item['type'],
                                                list(item['depends_on']), int(item.get('priority', 0)),
                                                item.get('marker_id'))
        self.rejected = list(plan.get('rejected', []))
        self.state = MissionState.WAITING_FOR_READY
        self.reason = 'waiting for navigation and localization'
        self.state_time = self.start_time = self.end_time = None
        self.schedule, self.active, self.effects = None, {}, []
        self.inputs, self.inputs_time = ExecutorInputs(), 0.
        self.replans = 0
        backup_speed = .1
        self.departure_time = (self.settings['departure_distance']/backup_speed+1.
                               if self.settings['departure_distance'] > 0 else 0.)

    # ------------------------------------------------------------------ queries
    @property
    def moving_robots(self):
        if self.state != MissionState.EXECUTING:
            return set()
        return {name for name, robot in self.robots.items() if robot.state in MOVING}

    @property
    def terminal(self):
        return self.state in (MissionState.COMPLETED, MissionState.FAILED, MissionState.STOPPED)

    def done(self, task):
        return all(self.tasks[value].state == TaskState.COMPLETED for value in task.depends_on)

    def summary(self):
        return {
            'state': self.state.name, 'reason': self.reason,
            'elapsed': ((self.end_time or self.inputs_time)-self.start_time
                        if self.start_time is not None else 0.),
            'tasks': {task.id: {'target': task.target, 'marker_id': task.marker_id, 'type': task.kind,
                                'state': task.state.name, 'robots': sorted(task.robots or {}),
                                'participants': task.participants, 'depends_on': task.depends_on,
                                'attempts': task.attempts, 'reason': task.reason,
                                'dispatched_at': task.dispatched_at, 'activated_at': task.activated_at,
                                'completed_at': task.completed_at, 'finished_at': task.finished_at}
                      for task in self.tasks.values()},
            'robots': {robot.name: {'state': robot.state.name, 'task': robot.task, 'queue': robot.queue,
                                    'failures': robot.failures} for robot in self.robots.values()},
            'rejected': self.rejected,
            'estimated_makespan': self.schedule.makespan if self.schedule else None,
            'replans': self.replans,
        }

    # ------------------------------------------------------------------ helpers
    def emit(self, *effect):
        self.effects.append(effect)

    def transition(self, state, now, reason):
        self.state, self.state_time, self.reason = state, now, reason
        self.emit('state', state.name, reason)

    def set_task(self, task, state, now, reason=''):
        task.state, task.reason = state, reason
        if state not in OPEN:
            task.finished_at = now
        self.emit('task', task.id, state.name, {'target': task.target, 'type': task.kind,
                                               'robots': sorted(task.robots), 'reason': reason, 'time': now})

    def pose(self, name):
        return tuple(self.inputs.poses.get(name) or self.start_poses.get(name) or (0., 0., 0.))

    def navigate(self, robot, pose, label, state, now):
        robot.state, robot.since, robot.outside_since = state, now, None
        self.emit('navigate', robot.name, list(pose), label)

    def stop(self, now, reason, state=MissionState.STOPPED):
        if self.terminal:
            return []
        self.end_time = now
        for task in self.tasks.values():
            if task.state in OPEN:
                self.set_task(task, TaskState.INTERRUPTED, now, reason)
        for robot in self.robots.values():
            if robot.state != RobotState.DISABLED:
                robot.state = RobotState.IDLE
            robot.task = robot.slot = None
            robot.queue.clear()
        self.transition(state, now, reason)
        self.emit('cancel_all')
        self.update_activation()
        return self.effects

    def update_activation(self):
        active = {} if self.terminal else {
            task.target: sorted(task.robots) for task in self.tasks.values() if task.state == TaskState.ACTIVE}
        if active != self.active:
            self.active = active
            self.emit('activate', dict(active))

    # ------------------------------------------------------------------ main loop
    def step(self, now, inputs):
        waited = max(0., now-self.inputs_time)
        for name in inputs.traffic_waits & self.inputs.traffic_waits & self.robots.keys():
            robot = self.robots[name]
            if robot.state in (RobotState.TO_STAGING, RobotState.TO_SLOT):
                robot.since += waited
        self.effects, self.inputs, self.inputs_time = [], inputs, now
        if self.terminal:
            return self.effects
        if self.state_time is None:
            self.state_time = now
        if self.state == MissionState.WAITING_FOR_READY:
            usable = [name for name in self.robots]
            if inputs.ready and all(inputs.localized.get(name, False) for name in usable):
                self.start_time = now
                self.transition(MissionState.EXECUTING, now, 'plan accepted; robots localized')
                self.replan(now, 'initial allocation')
            elif now-self.state_time > self.settings['ready_timeout']:
                self.stop(now, 'navigation/localization not ready in time', MissionState.FAILED)
                return self.effects
            if self.state != MissionState.EXECUTING:
                return self.effects
        budget = self.settings['time_budget']
        if budget > 0 and now-self.start_time >= budget:
            return self.stop(now, 'mission time budget exhausted', MissionState.FAILED)

        for phase in (self.update_navigation, self.start_released_tasks, self.check_rescues, self.dispatch):
            phase(now)
            if self.terminal:  # A replan may have found no feasible allocation.
                return self.effects
        self.update_activation()
        if not any(task.state in OPEN for task in self.tasks.values()):
            self.finish(now)
        return self.effects

    def update_navigation(self, now):
        timeout = self.settings['navigation_timeout']
        for robot in self.robots.values():
            status = self.inputs.navigation.get(robot.name)
            if robot.state == RobotState.DEPARTING:
                if status == 'SUCCEEDED' or status in NAV_FAILURES:
                    robot.state, robot.since = RobotState.IDLE, now
                elif now-robot.since >= self.settings['departure_timeout']:
                    self.emit('cancel', robot.name)
                    robot.state, robot.since = RobotState.IDLE, now
            elif robot.state in (RobotState.TO_STAGING, RobotState.TO_SLOT):
                if status == 'SUCCEEDED':
                    robot.failures = 0
                    robot.state = RobotState.STAGED if robot.state == RobotState.TO_STAGING else RobotState.IN_SLOT
                    robot.since = now
                    self.emit('arrived', robot.name, robot.state.name, robot.task)
                elif status in NAV_FAILURES or now-robot.since >= timeout:
                    if robot.state == RobotState.TO_STAGING:
                        self.emit('cancel', robot.name)
                        robot.state, robot.since = RobotState.WAITING_FOR_SLOT, now
                        self.emit('note', robot.name, 'Staging approach unavailable; keep assignment for final slot')
                        continue
                    outcome = status if status in NAV_FAILURES else 'timed out'
                    self.robot_failed(robot, now, f'{robot.name} navigation {outcome} '
                                                  f'toward {self.tasks[robot.task].target}')

    def start_released_tasks(self, now):
        """Prerequisites done: activate the rescue and move waiting robots into their slots."""
        for task in self.tasks.values():
            if task.state == TaskState.DISPATCHED and self.done(task):
                task.activated_at = now
                self.set_task(task, TaskState.ACTIVE, now, 'prerequisites completed')
            if task.state != TaskState.ACTIVE:
                continue
            for name, slot in task.robots.items():
                robot = self.robots[name]
                if robot.task == task.id and robot.state in (RobotState.STAGED, RobotState.WAITING_FOR_SLOT):
                    self.navigate(robot, self.geometry[task.target]['slots'][slot],
                                  f'{task.id}:slot{slot}', RobotState.TO_SLOT, now)

    def check_rescues(self, now):
        for task in list(self.tasks.values()):
            if task.state != TaskState.ACTIVE:
                continue
            check = self.inputs.verification.get(task.target, {})
            if check.get('completed'):
                self.complete(task, now)
                continue
            geometry = self.geometry[task.target]
            participants = [self.robots[name] for name in task.robots]
            if all(robot.task == task.id and robot.state == RobotState.IN_SLOT for robot in participants):
                last_arrival = max(robot.since for robot in participants)
                if now-last_arrival >= geometry['hold']+self.settings['hold_grace']:
                    self.fail_task(task, now, 'timed out waiting for a verified continuous hold')
                    self.replan(now, f'{task.id} hold timed out')
                    continue
            radius = geometry['radius']
            for name in task.robots:
                robot = self.robots[name]
                if robot.task != task.id or robot.state != RobotState.IN_SLOT:
                    continue
                distance = (check.get('distances') or {}).get(name)
                if distance is not None and distance <= radius:
                    robot.outside_since = None
                    continue
                robot.outside_since = robot.outside_since if robot.outside_since is not None else now
                if now-robot.outside_since > self.settings['position_timeout']:
                    task.attempts += 1
                    if task.attempts >= self.settings['max_task_attempts']:
                        self.fail_task(task, now, f'{name} could not hold a position inside the rescue radius')
                        self.replan(now, f'{task.id} failed')
                        break
                    self.navigate(robot, self.geometry[task.target]['slots'][task.robots[name]],
                                  f'{task.id}:slot{task.robots[name]}', RobotState.TO_SLOT, now)
                    self.emit('note', name, f'outside the {task.target} radius; re-approaching')

    def dispatch(self, now):
        planned = self.schedule.by_task() if self.schedule else {}
        blocked_staging = set()
        for task_id, assignment in planned.items():
            task = self.tasks[task_id]
            if task.state != TaskState.PENDING or self.done(task):
                continue
            geometry = self.geometry[task.target]
            for name, slot in assignment.robots.items():
                stage = geometry['staging'][slot]
                if (self.travel.disconnected(self.pose(name), stage)
                        or self.travel.disconnected(stage, geometry['slots'][slot])):
                    blocked_staging.add(task_id)
                    break
        if blocked_staging:
            for robot in self.robots.values():
                if robot.state == RobotState.IDLE and robot.task is None:
                    robot.queue = [task_id for task_id in robot.queue if task_id not in blocked_staging]

        for robot in sorted(self.robots.values(), key=lambda value: value.name):
            if robot.state != RobotState.IDLE or robot.task is not None:
                continue
            while robot.queue and self.tasks[robot.queue[0]].state not in OPEN:
                robot.queue.pop(0)
            if not robot.queue:
                continue
            task = self.tasks[robot.queue[0]]
            if now < task.retry_at:
                continue
            assignment = planned.get(task.id)
            if task.id in blocked_staging:
                continue
            slots = task.robots if task.state in COMMITTED else assignment.robots if assignment else {}
            if robot.name not in slots:
                robot.queue.pop(0)
                continue
            slot = slots[robot.name]
            geometry = self.geometry[task.target]
            if task.state == TaskState.PENDING:
                task.robots = dict(slots)
                task.dispatched_at = now
                self.set_task(task, TaskState.DISPATCHED, now,
                              'prerequisites pending: staging' if not self.done(task) else 'heading to rescue zone')
            robot.queue.pop(0)
            robot.task, robot.slot = task.id, slot
            if task.state == TaskState.ACTIVE or self.done(task):
                self.navigate(robot, geometry['slots'][robot.slot], f'{task.id}:slot{robot.slot}',
                              RobotState.TO_SLOT, now)
            else:
                self.navigate(robot, geometry['staging'][robot.slot], f'{task.id}:staging{robot.slot}',
                              RobotState.TO_STAGING, now)
        self.start_released_tasks(now)

    # ------------------------------------------------------------------ outcomes
    def release(self, task, now, depart):
        for name in task.robots:
            robot = self.robots.get(name)
            if robot is None:
                continue
            if robot.task != task.id:
                continue
            robot.task = robot.slot = None
            if robot.state == RobotState.DISABLED:
                continue
            if depart and robot.state == RobotState.IN_SLOT:
                robot.state, robot.since = RobotState.DEPARTING, now
                self.emit('backup', name, self.settings['departure_distance'])
            else:
                if robot.state in MOVING:
                    self.emit('cancel', name)
                robot.state, robot.since = RobotState.IDLE, now

    def complete(self, task, now):
        task.completed_at, task.participants = now, sorted(task.robots)
        self.set_task(task, TaskState.COMPLETED, now, 'verified continuous hold')
        remaining = any(other.state in OPEN for other in self.tasks.values())
        self.release(task, now, depart=remaining and self.settings['departure_distance'] > 0)
        if remaining:
            self.replan(now, f'{task.id} completed')

    def fail_task(self, task, now, reason):
        self.release(task, now, depart=False)
        self.set_task(task, TaskState.FAILED, now, reason)
        self.propagate(now)

    def propagate(self, now):
        changed = True
        while changed:
            changed = False
            for task in self.tasks.values():
                if task.state not in OPEN:
                    continue
                blocked = [value for value in task.depends_on
                           if self.tasks[value].state in (TaskState.FAILED, TaskState.INFEASIBLE)]
                if blocked:
                    self.release(task, now, depart=False)
                    self.set_task(task, TaskState.INFEASIBLE, now, f'prerequisite {blocked[0]} cannot be completed')
                    changed = True

    def robot_failed(self, robot, now, reason):
        task = self.tasks[robot.task]
        leg = (robot.name, robot.slot)
        task.failed_legs[leg] = task.failed_legs.get(leg, 0) + 1
        robot.failures += 1
        task.attempts += 1
        self.emit('cancel', robot.name)
        self.emit('clear_costmaps', robot.name)
        self.emit('note', robot.name, reason)
        if robot.failures >= self.settings['max_robot_failures']:
            robot.state = RobotState.DISABLED
            self.emit('note', robot.name, 'withdrawn after repeated navigation failures')
        if task.attempts >= self.settings['max_task_attempts']:
            self.fail_task(task, now, reason)
        else:
            # Release every robot of the task; the next allocation may pick others.
            self.release(task, now, depart=False)
            task.robots, task.dispatched_at, task.activated_at = {}, None, None
            task.retry_at = now + self.settings['retry_wait']
            self.set_task(task, TaskState.PENDING, now, f'retry after: {reason}')
        self.replan(now, reason)

    def finish(self, now):
        failed = [task.id for task in self.tasks.values() if task.state != TaskState.COMPLETED]
        if failed:
            self.stop(now, f'finished with incomplete tasks: {", ".join(failed)}', MissionState.FAILED)
        else:
            self.stop(now, 'all tasks completed', MissionState.COMPLETED)

    # ------------------------------------------------------------------ allocation
    def replan(self, now, reason):
        usable = [name for name, robot in self.robots.items() if robot.state != RobotState.DISABLED]
        poses = {name: self.pose(name) for name in usable}
        specs = {}
        for task in self.tasks.values():
            if task.state not in OPEN:
                continue
            geometry = self.geometry[task.target]
            hold = geometry['hold']
            if task.state == TaskState.ACTIVE:
                held = self.inputs.verification.get(task.target, {}).get('held_seconds') or 0.
                hold = max(0., hold-held)
            spec = TaskSpec(task.id, task.target, task.kind, geometry['slots'], geometry['staging'],
                            hold, list(task.depends_on), task.priority, task.failed_legs)
            fixed_assignment = task.robots if task.state in COMMITTED else None
            if next(slot_assignments(spec, poses, self.travel, fixed_assignment), None) is None:
                detail = (f'only {len(usable)} usable robot(s)' if len(usable) < spec.robots_needed
                          else 'no valid reachable robot/slot assignment remains')
                self.release(task, now, depart=False)
                self.set_task(task, TaskState.INFEASIBLE, now, detail)
                continue
            specs[task.id] = spec
        self.propagate(now)
        open_tasks = {task.id: task for task in self.tasks.values() if task.state in OPEN}
        if not open_tasks:
            return
        specs = {task_id: specs[task_id] for task_id in open_tasks}
        robots = []
        for name in usable:
            record = self.robots[name]
            ready = now+(self.departure_time if record.state == RobotState.DEPARTING else 0.)
            robots.append(RobotSpec(name, self.pose(name), ready))
        fixed = {task.id: dict(task.robots) for task in open_tasks.values() if task.state in COMMITTED}
        reservations = {}
        for name in usable:
            current = self.robots[name].task
            values = [current] if current in fixed else []
            values += sorted((task_id for task_id, assignment in fixed.items()
                              if name in assignment and task_id != current),
                             key=lambda value: self.tasks[value].dispatched_at or 0.)
            reservations[name] = values
        done = {task.id: task.completed_at for task in self.tasks.values() if task.state == TaskState.COMPLETED}
        schedule = plan_schedule(specs, robots, self.travel, now, done, fixed, reservations,
                                 self.departure_time, self.settings['planning_time'])
        if schedule is None:
            self.stop(now, f'no feasible allocation ({reason})', MissionState.FAILED)
            return
        self.schedule, self.replans = schedule, self.replans+1
        queues = schedule.queues()
        for name in self.robots:
            record = self.robots[name]
            record.queue = [task_id for task_id in queues.get(name, []) if task_id != record.task]
        self.emit('schedule', reason, {
            'makespan': round(schedule.makespan-now, 2), 'exhaustive': schedule.complete,
            'assignments': [{'task': item.task, 'target': self.tasks[item.task].target,
                             'robots': item.robots, 'staged': item.staged,
                             'start': round(item.start-now, 2), 'finish': round(item.finish-now, 2)}
                            for item in sorted(schedule.assignments, key=lambda value: value.start)]})
