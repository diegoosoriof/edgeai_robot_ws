"""Task executor against a simple kinematic world and the real rescue verifier."""

import math

import numpy as np

from edgeai_rescue.executor import ExecutorInputs, MissionExecutor, MissionState, RobotState, TaskState
from edgeai_rescue.geometry import OccupancyGrid, Pose2D, staging_poses, target_slots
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


def wall_grid():
    data = np.zeros((20, 20), dtype=np.int16)
    data[:, 10] = 100
    return OccupancyGrid(data, .05)


def custom_geometry(**targets):
    return {name: {'slots': slots, 'staging': staging, 'radius': .5, 'hold': 10.}
            for name, (slots, staging) in targets.items()}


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
    world = World(['robot1', 'robot2'], fail_first=['robot2'])
    executor, world = run([{'id': 'a', 'target': 'T2'}], ['robot1', 'robot2'],
                          {'max_robot_failures': 1}, world=world)
    assert executor.state == MissionState.COMPLETED
    assert executor.tasks['a'].attempts == 1
    assert executor.tasks['a'].participants == ['robot1']
    assert executor.robots['robot2'].state == RobotState.DISABLED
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
    assert executor.tasks['a'].attempts == 2
    assert executor.state == MissionState.FAILED and 'incomplete tasks' in executor.reason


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


def test_proven_disconnection_marks_normal_rescue_infeasible_without_navigation():
    plan = validate_plan({'tasks': [{'id': 'rescue', 'target': 'T2'}]}, CATALOG, 1)
    target_geometry = custom_geometry(T2=([[.75, .25, 0.]], [[.75, .5, 0.]]))
    executor = MissionExecutor(plan, target_geometry, ['r1'], TravelModel(wall_grid()),
                               {'departure_distance': 0.}, {'r1': (.25, .25, 0.)})
    effects = executor.step(1., ExecutorInputs(ready=True, localized={'r1': True},
                                               poses={'r1': (.25, .25, 0.)}))
    assert executor.tasks['rescue'].state == TaskState.INFEASIBLE
    assert executor.state == MissionState.FAILED
    assert not any(effect[0] == 'navigate' for effect in effects)


def test_cooperative_rescue_is_infeasible_with_only_one_reachable_robot():
    plan = validate_plan({'tasks': [{'id': 'pair', 'target': 'TC1'}]}, CATALOG, 2)
    target_geometry = custom_geometry(
        TC1=([[.75, .2, 0.], [.85, .3, 0.]], [[.75, .6, 0.], [.85, .6, 0.]])
    )
    starts = {'left': (.25, .25, 0.), 'right': (.75, .25, 0.)}
    executor = MissionExecutor(plan, target_geometry, list(starts), TravelModel(wall_grid()),
                               {'departure_distance': 0.}, starts)
    effects = executor.step(1., ExecutorInputs(ready=True, localized=dict.fromkeys(starts, True),
                                               poses=starts))
    assert executor.tasks['pair'].state == TaskState.INFEASIBLE
    assert not any(effect[0] == 'navigate' for effect in effects)


def test_infeasible_task_and_prerequisites_do_not_block_independent_rescue():
    plan = validate_plan({'tasks': [
        {'id': 'blocked', 'target': 'T2'},
        {'id': 'dependent', 'target': 'T3', 'depends_on': ['blocked']},
        {'id': 'independent', 'target': 'T1'},
    ]}, CATALOG, 2)
    target_geometry = custom_geometry(
        T1=([[.2, .2, 0.]], [[.2, .4, 0.]]),
        T2=([[.75, .2, 0.]], [[.75, .4, 0.]]),
        T3=([[.2, .8, 0.]], [[.2, .6, 0.]])
    )
    starts = {'r1': (.2, .2, 0.), 'r2': (.25, .8, 0.)}
    executor = MissionExecutor(plan, target_geometry, list(starts), TravelModel(wall_grid()),
                               {'departure_distance': 0.}, starts)
    effects = executor.step(1., ExecutorInputs(ready=True, localized=dict.fromkeys(starts, True),
                                               poses=starts))
    assert executor.tasks['blocked'].state == TaskState.INFEASIBLE
    assert executor.tasks['dependent'].state == TaskState.INFEASIBLE
    assert executor.tasks['independent'].state == TaskState.ACTIVE
    assert any(effect[0] == 'navigate' and effect[3] == 'independent:slot0' for effect in effects)
    assert executor.state == MissionState.EXECUTING


def test_invalid_fixed_assignment_does_not_stop_independent_task():
    plan = validate_plan({'tasks': [
        {'id': 'invalid', 'target': 'T1'},
        {'id': 'valid', 'target': 'T2'},
    ]}, CATALOG, 1)
    executor = MissionExecutor(plan, geometry(), ['r1'], TravelModel(),
                               {'departure_distance': 0.}, {'r1': STARTS['robot1']})
    executor.tasks['invalid'].state = TaskState.DISPATCHED
    executor.tasks['invalid'].robots = {'retired-robot': 0}
    effects = executor.step(1., ExecutorInputs(ready=True, localized={'r1': True},
                                               poses={'r1': STARTS['robot1']}))
    assert executor.tasks['invalid'].state == TaskState.INFEASIBLE
    assert executor.tasks['valid'].state == TaskState.ACTIVE
    assert any(effect[0] == 'navigate' and effect[3] == 'valid:slot0' for effect in effects)
    assert executor.state == MissionState.EXECUTING


def test_disconnected_staging_route_defers_task_until_prerequisite_finishes():
    plan = validate_plan({'tasks': [
        {'id': 'first', 'target': 'T1'},
        {'id': 'second', 'target': 'T2', 'depends_on': ['first']},
    ]}, CATALOG, 2)
    target_geometry = custom_geometry(
        T1=([[.2, .3, 0.]], [[.2, .6, 0.]]),
        T2=([[.2, .8, 0.]], [[.8, .8, 0.]])
    )
    starts = {'r1': (.2, .2, 0.), 'r2': (.8, .2, 0.)}
    executor = MissionExecutor(plan, target_geometry, list(starts), TravelModel(wall_grid()),
                               {'departure_distance': 0.}, starts)
    first_effects = executor.step(1., ExecutorInputs(ready=True, localized=dict.fromkeys(starts, True),
                                                     poses=starts))
    navigation, = [effect for effect in first_effects if effect[0] == 'navigate']
    assert navigation[3] == 'first:slot0'
    assert executor.tasks['second'].state == TaskState.PENDING

    robot = navigation[1]
    poses = {**starts, robot: (.2, .3, 0.)}
    second_effects = executor.step(2., ExecutorInputs(
        ready=True, localized=dict.fromkeys(starts, True), poses=poses,
        navigation={robot: 'SUCCEEDED'}, verification={'T1': {'completed': True}}))
    assert executor.tasks['first'].state == TaskState.COMPLETED
    assert executor.tasks['second'].state == TaskState.ACTIVE
    assert any(effect[0] == 'navigate' and effect[3] == 'second:slot0' for effect in second_effects)


def test_operator_stop_interrupts_open_tasks_and_preserves_completed_records():
    plan = validate_plan({'tasks': [
        {'id': 'completed', 'target': 'T1'},
        {'id': 'open', 'target': 'T2'},
    ]}, CATALOG, 1)
    executor = MissionExecutor(plan, geometry(), ['r1'], TravelModel())
    completed = executor.tasks['completed']
    completed.state, completed.completed_at, completed.finished_at = TaskState.COMPLETED, 5., 5.
    completed.participants = ['r1']
    executor.tasks['open'].state = TaskState.ACTIVE
    executor.state, executor.start_time = MissionState.EXECUTING, 1.

    executor.stop(6., 'operator stop')

    assert executor.state == MissionState.STOPPED
    assert completed.state == TaskState.COMPLETED and completed.completed_at == 5.
    assert executor.tasks['open'].state == TaskState.INTERRUPTED


def test_stationary_hold_wait_is_bounded():
    class NeverVerified(World):
        def inputs(self, now):
            result = super().inputs(now)
            result.verification['T2']['completed'] = False
            return result

    executor, _ = run([{'id': 'a', 'target': 'T2'}], ['robot1'], {'hold_grace': .2},
                      world=NeverVerified(['robot1']))
    assert executor.state == MissionState.FAILED
    assert executor.tasks['a'].state == TaskState.FAILED
    assert 'continuous hold' in executor.tasks['a'].reason
