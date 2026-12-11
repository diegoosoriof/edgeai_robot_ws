"""Task executor against a simple kinematic world and the real rescue verifier."""

import math

from edgeai_rescue.executor import ExecutorInputs, MissionExecutor, MissionState, RobotState, TaskState
from edgeai_rescue.geometry import Pose2D, staging_poses, target_slots
from edgeai_rescue.mission_plan import validate_plan
from edgeai_rescue.scheduler import TravelModel
from edgeai_rescue.verification import LocalizedPose, RescueVerifier


TARGETS = {
    'T1': {'id': 11, 'type': 'single_rescue', 'center': [1., 8.], 'radius': .5, 'hold_seconds': 10.,
           'slots': [[1.4, 8., math.pi]]},
    'T2': {'id': 12, 'type': 'single_rescue', 'center': [5., 8.], 'radius': .5, 'hold_seconds': 10.,
           'slots': [[5., 7.6, math.pi/2]]},
    'T3': {'id': 13, 'type': 'single_rescue', 'center': [9., 8.], 'radius': .5, 'hold_seconds': 10.,
           'slots': [[8.6, 8., 0.]]},
    'TC1': {'id': 21, 'type': 'cooperative_rescue', 'center': [5., 3.], 'radius': .7, 'hold_seconds': 10.,
            'slots': [[4.7, 3.4, -math.pi/2], [5.3, 3.4, -math.pi/2]]},
}
CATALOG = {name: {'name': name, 'marker_id': item['id'],
                  'type': 'cooperative' if item['type'] == 'cooperative_rescue' else 'normal'}
           for name, item in TARGETS.items()}
STARTS = {'robot1': (4., 0., 0.), 'robot2': (5., 0., 0.), 'robot3': (6., 0., 0.), 'robot4': (7., 0., 0.)}
SPEED = .5
RULEBOOK = [{'id': 't2', 'target': 'T2'}, {'id': 't1', 'target': 'T1', 'depends_on': ['t2']},
            {'id': 't3', 'target': 'T3', 'depends_on': ['t2']},
            {'id': 'tc1', 'target': 'TC1', 'depends_on': ['t1', 't3']}]


class World:
    """Robots drive straight at SPEED; the verifier sees perfect localization."""

    def __init__(self, robots, fail_first=()):
        self.robots = list(robots)
        self.poses = {name: STARTS[name] for name in self.robots}
        self.motion, self.status = {}, {}
        self.fail_first = set(fail_first)
        config = {'robots': {name: {} for name in self.robots}, 'targets': TARGETS,
                  'localization': {'max_tf_age': .5, 'max_pose_age': 2.5, 'max_scan_age': .5,
                                   'max_xy_variance': .02, 'max_yaw_variance': .1, 'max_observation_gap': .5}}
        self.verifier = RescueVerifier(config)
        self.inside_log = []  # (time, target, robots inside the radius)

    def apply(self, now, effects):
        for kind, *values in effects:
            if kind == 'navigate':
                robot, goal, _ = values
                if robot in self.fail_first:
                    self.fail_first.discard(robot)
                    self.status[robot], self.motion[robot] = 'FAILED', None
                    continue
                self.motion[robot] = (tuple(goal), now)
                self.status[robot] = 'ACTIVE'
            elif kind == 'backup':
                x, y, yaw = self.poses[values[0]]
                self.poses[values[0]] = (x-values[1]*math.cos(yaw), y-values[1]*math.sin(yaw), yaw)
                self.motion[values[0]], self.status[values[0]] = None, 'SUCCEEDED'
            elif kind == 'cancel':
                self.motion[values[0]], self.status[values[0]] = None, 'CANCELED'
            elif kind == 'cancel_all':
                self.motion = {}
            elif kind == 'activate':
                self.verifier.set_active(values[0])

    def advance(self, now, dt):
        for robot, motion in list(self.motion.items()):
            if not motion:
                continue
            goal, _ = motion
            x, y, _ = self.poses[robot]
            distance = math.hypot(goal[0]-x, goal[1]-y)
            if distance <= SPEED*dt:
                self.poses[robot], self.motion[robot], self.status[robot] = goal, None, 'SUCCEEDED'
            else:
                step = SPEED*dt/distance
                self.poses[robot] = (x+(goal[0]-x)*step, y+(goal[1]-y)*step, goal[2])

    def inputs(self, now):
        observed = {robot: LocalizedPose(Pose2D(*pose), now, now, now, .001, .001)
                    for robot, pose in self.poses.items()}
        result = self.verifier.sample(now, observed)
        for name, target in TARGETS.items():
            inside = sorted(robot for robot, (x, y, _) in self.poses.items()
                            if math.hypot(x-target['center'][0], y-target['center'][1]) <= target['radius'])
            self.inside_log.append((now, name, inside))
        return ExecutorInputs(ready=True, localized={robot: True for robot in self.robots},
                              poses=dict(self.poses), navigation=dict(self.status),
                              verification=result['targets'])


def geometry():
    return {name: {'slots': target_slots(target), 'staging': staging_poses(target, margin=.3),
                   'radius': target['radius'], 'hold': target['hold_seconds']}
            for name, target in TARGETS.items()}


def run(tasks, robots, settings=None, world=None, limit=600.):
    plan = validate_plan({'tasks': tasks}, CATALOG, len(robots))
    world = world or World(robots)
    executor = MissionExecutor(plan, geometry(), robots, TravelModel(speed=SPEED, overhead=0., detour=1.),
                               {'departure_distance': .4, **(settings or {})}, STARTS)
    now, dt = 1., .1
    while not executor.terminal and now < limit:
        world.apply(now, executor.step(now, world.inputs(now)))
        world.advance(now, dt)
        now = round(now+dt, 6)
    return executor, world


def first_dwell(world, target, seconds=5.):
    """First time a robot has stayed inside the radius for ``seconds``.

    Driving through a zone is harmless: the continuous dwell resets on leaving.
    """
    since = None
    for time, name, inside in world.inside_log:
        if name != target:
            continue
        since = (since if since is not None else time) if inside else None
        if since is not None and time-since >= seconds:
            return since
    return None


def test_rulebook_mission_respects_order_and_waits_outside_the_zones():
    executor, world = run(RULEBOOK, ['robot1', 'robot2'])
    assert executor.state == MissionState.COMPLETED, executor.reason
    tasks = executor.tasks
    assert all(task.state == TaskState.COMPLETED for task in tasks.values())
    t2 = tasks['t2'].completed_at
    assert tasks['t1'].completed_at > t2 and tasks['t3'].completed_at > t2
    assert tasks['tc1'].completed_at > max(tasks['t1'].completed_at, tasks['t3'].completed_at)
    # No zone is entered before its prerequisites are verified complete.
    assert first_dwell(world, 'T1') >= t2 and first_dwell(world, 'T3') >= t2
    assert first_dwell(world, 'TC1') >= max(tasks['t1'].completed_at, tasks['t3'].completed_at)
    assert len(set(tasks['tc1'].participants)) == 2
    # T1 and T3 run in parallel on different robots.
    assert set(tasks['t1'].participants) != set(tasks['t3'].participants)


def test_a_robot_stages_while_the_prerequisite_runs():
    executor, world = run([{'id': 'a', 'target': 'T2'}, {'id': 'b', 'target': 'T1', 'depends_on': ['a']}],
                          ['robot1', 'robot2'])
    assert executor.state == MissionState.COMPLETED
    a, b = executor.tasks['a'], executor.tasks['b']
    assert set(a.participants).isdisjoint(b.participants)
    # b's robot left at the start, so it entered right after a and finished well before a sequential plan.
    assert b.dispatched_at < a.completed_at
    assert b.completed_at-a.completed_at < 10.+3.


def test_independent_targets_are_rescued_simultaneously_with_four_robots():
    tasks = [{'id': name.lower(), 'target': name} for name in TARGETS]
    executor, _ = run(tasks, ['robot1', 'robot2', 'robot3', 'robot4'])
    assert executor.state == MissionState.COMPLETED
    participants = [robot for task in executor.tasks.values() for robot in task.participants]
    assert set(participants) == {'robot1', 'robot2', 'robot3', 'robot4'}
    finishes = [task.completed_at for task in executor.tasks.values()]
    # All four tasks overlap in time; sequential execution would need 40 s of holds alone.
    assert max(finishes)-executor.start_time < 40.


def test_navigation_failure_reallocates_and_completes():
    world = World(['robot1', 'robot2'], fail_first=['robot1', 'robot2'])
    executor, world = run([{'id': 'a', 'target': 'T2'}], ['robot1', 'robot2'], world=world)
    assert executor.state == MissionState.COMPLETED
    assert executor.tasks['a'].attempts in (1, 2)
    assert executor.replans >= 2


def test_repeated_failures_fail_the_task_and_block_dependants():
    class Broken(World):
        """T2 cannot be reached; T1's staging pose can."""
        def apply(self, now, effects):
            super().apply(now, effects)
            for robot, motion in self.motion.items():
                if motion and math.dist(motion[0][:2], TARGETS['T2']['center']) < 1.5:
                    self.status[robot], self.motion[robot] = 'FAILED', None

    executor, _ = run([{'id': 'a', 'target': 'T2'}, {'id': 'b', 'target': 'T1', 'depends_on': ['a']}],
                      ['robot1', 'robot2'], {'max_task_attempts': 2}, world=Broken(['robot1', 'robot2']))
    assert executor.tasks['a'].state == TaskState.FAILED
    assert executor.tasks['b'].state == TaskState.INFEASIBLE
    assert executor.tasks['b'].dispatched_at is not None  # Its robot had been staging; now released.
    assert all(robot.task is None for robot in executor.robots.values())
    assert executor.state == MissionState.COMPLETED and 'not completed' in executor.reason


def test_single_robot_runs_normal_targets_in_order():
    executor, world = run([{'id': 'a', 'target': 'T3'}, {'id': 'b', 'target': 'T1', 'depends_on': ['a']}],
                          ['robot1'])
    assert executor.state == MissionState.COMPLETED
    assert executor.tasks['b'].completed_at > executor.tasks['a'].completed_at
    assert executor.robots['robot1'].state == RobotState.IDLE
    assert not executor.moving_robots


def test_time_budget_stops_the_mission_safely():
    executor, _ = run(RULEBOOK, ['robot1', 'robot2'], {'time_budget': 20.})
    assert executor.state == MissionState.FAILED and 'budget' in executor.reason
    assert not executor.moving_robots


def test_traffic_wait_preserves_assignment_but_mission_budget_expires():
    plan = validate_plan({'tasks': [{'id': 't1', 'target': 'T1'}]}, CATALOG, 1)
    mission = MissionExecutor(plan, geometry(), ['robot1'], TravelModel(None),
                              {'time_budget': 40., 'navigation_timeout': 5.}, STARTS)
    world = World(['robot1'])
    world.apply(1., mission.step(1., world.inputs(1.)))
    assert 'robot1' in world.motion
    for now in range(2, 41):
        inputs = world.inputs(now)
        inputs.traffic_waits = {'robot1'}
        effects = mission.step(now, inputs)
        assert not any(effect[0] in ('schedule', 'navigate', 'cancel') for effect in effects)
    assert mission.robots['robot1'].failures == 0
    mission.step(41., world.inputs(41.))
    assert mission.state == MissionState.FAILED and 'time budget' in mission.reason


def test_releasing_c1_preserves_an_active_staging_goal_until_arrival():
    plan = validate_plan({'tasks': [{'id': 'solo', 'target': 'T1'},
                                    {'id': 'pair', 'target': 'TC1', 'depends_on': ['solo']}]}, CATALOG, 2)
    executor = MissionExecutor(plan, geometry(), ['robot1', 'robot2'], TravelModel(None), {}, STARTS)
    executor.tasks['solo'].state = TaskState.COMPLETED
    task = executor.tasks['pair']
    task.state, task.robots = TaskState.DISPATCHED, {'robot1': 0, 'robot2': 1}
    blue, orange = executor.robots['robot1'], executor.robots['robot2']
    blue.task, blue.slot, blue.state = 'pair', 0, RobotState.TO_STAGING
    orange.task, orange.slot, orange.state = 'pair', 1, RobotState.STAGED

    executor.start_released_tasks(20.)
    assert task.state == TaskState.ACTIVE and blue.state == RobotState.TO_STAGING
    assert [e[1] for e in executor.effects if e[0] == 'navigate'] == ['robot2']
    blue.state = RobotState.STAGED
    executor.start_released_tasks(24.)
    executor.start_released_tasks(24.1)
    assert blue.state == RobotState.TO_SLOT and orange.state == RobotState.TO_SLOT
    assert [e[1] for e in executor.effects if e[0] == 'navigate'] == ['robot2', 'robot1']


def test_failed_staging_approach_preserves_peer_route_and_attempt_budget():
    plan = validate_plan({'tasks': [{'id': 'solo', 'target': 'T1'},
                                    {'id': 'pair', 'target': 'TC1', 'depends_on': ['solo']}]}, CATALOG, 2)
    executor = MissionExecutor(plan, geometry(), ['robot1', 'robot2'], TravelModel(None), {}, STARTS)
    task = executor.tasks['pair']
    task.state, task.robots = TaskState.DISPATCHED, {'robot1': 0, 'robot2': 1}
    blue, orange = executor.robots['robot1'], executor.robots['robot2']
    blue.task, blue.slot, blue.state = 'pair', 0, RobotState.TO_STAGING
    orange.task, orange.slot, orange.state = 'pair', 1, RobotState.TO_STAGING
    executor.inputs = ExecutorInputs(navigation={'robot1': 'ACTIVE', 'robot2': 'FAILED'})
    executor.update_navigation(10.)
    executor.start_released_tasks(10.)
    assert blue.state == RobotState.TO_STAGING and orange.state == RobotState.WAITING_FOR_SLOT
    assert ('cancel', 'robot1') not in executor.effects and task.attempts == 0
    executor.tasks['solo'].state = TaskState.COMPLETED
    executor.start_released_tasks(12.)
    assert blue.state == RobotState.TO_STAGING and orange.state == RobotState.TO_SLOT


def test_failed_slot_retry_allows_a_costmap_refresh_before_redispatch():
    plan = validate_plan({'tasks': [{'id': 'solo', 'target': 'T1'}]}, CATALOG, 1)
    mission = MissionExecutor(plan, geometry(), ['robot1'], TravelModel(None), {'retry_wait': 2.}, STARTS)
    world = World(['robot1'], fail_first=['robot1'])
    world.apply(1., mission.step(1., world.inputs(1.)))
    assert not any(e[0] == 'navigate' for e in mission.step(1.1, world.inputs(1.1)))
    assert mission.tasks['solo'].attempts == 1
    assert not any(e[0] == 'navigate' for e in mission.step(3., world.inputs(3.)))
    assert any(e[0] == 'navigate' for e in mission.step(3.2, world.inputs(3.2)))


def test_retry_sends_an_idle_teammate_when_the_nearest_robot_cannot_reach_target():
    class UnreachableFromRobot1(World):
        def apply(self, now, effects):
            super().apply(now, effects)
            if self.motion.get('robot1'):
                self.status['robot1'], self.motion['robot1'] = 'FAILED', None

    robots = ['robot1', 'robot2']
    mission, world = run([{'id': 'solo', 'target': 'T1'}], robots, world=UnreachableFromRobot1(robots))
    task = mission.tasks['solo']
    assert task.state == TaskState.COMPLETED and task.participants == ['robot2']
    assert task.failed_legs == {('robot1', 0): 1} and task.attempts == 1
