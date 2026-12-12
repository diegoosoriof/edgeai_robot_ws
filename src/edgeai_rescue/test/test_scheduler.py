"""Allocation: parallelism, precedence with staging, cooperative pairing and commitments."""

from itertools import permutations, product
import math
from pathlib import Path

import numpy as np

from edgeai_rescue.geometry import OccupancyGrid
from edgeai_rescue.scheduler import (
    Reachability, RobotSpec, TaskSpec, TravelModel, plan_schedule, slot_assignments,
)


PACKAGE = Path(__file__).resolve().parents[1]
TRAVEL = TravelModel(speed=1., overhead=0., detour=1.)  # Euclidean metres = seconds.


def task(name, x, y, kind='normal', after=(), hold=10., priority=0):
    slots = [[x, y, 0.]] if kind == 'normal' else [[x-.3, y, 0.], [x+.3, y, 0.]]
    staging = [[slot[0], slot[1]-1., 0.] for slot in slots]
    return name, TaskSpec(name, name.upper(), kind, slots, staging, hold, list(after), priority)


def test_independent_targets_run_in_parallel_with_the_nearest_robots():
    tasks = dict([task('a', 0, 5), task('b', 10, 5)])
    robots = [RobotSpec('r1', (10, 0), 0.), RobotSpec('r2', (0, 0), 0.)]
    schedule = plan_schedule(tasks, robots, TRAVEL, 0.)
    assignments = schedule.by_task()
    assert assignments['a'].robots == {'r2': 0} and assignments['b'].robots == {'r1': 0}
    assert math.isclose(schedule.makespan, 15.) and schedule.complete


def test_prerequisites_make_the_robot_wait_outside_and_enter_on_completion():
    # b depends on a; the robot for b would arrive long before a completes.
    tasks = dict([task('a', 0, 20), task('b', 3, 1, after=['a'])])
    robots = [RobotSpec('r1', (0, 0), 0.), RobotSpec('r2', (3, 0), 0.)]
    item = plan_schedule(tasks, robots, TRAVEL, 0.).by_task()
    assert item['a'].robots == {'r1': 0} and item['b'].robots == {'r2': 0}
    assert item['b'].staged == {'r2': True}
    # Enter from the staging pose (1 m away) once a has finished.
    assert math.isclose(item['b'].start, item['a'].finish+1.)


def test_cooperative_targets_use_two_distinct_robots_and_start_together():
    tasks = dict([task('c', 5, 5, 'cooperative')])
    robots = [RobotSpec('r1', (0, 5), 0.), RobotSpec('r2', (10, 5), 0.), RobotSpec('r3', (5, -20), 0.)]
    item = plan_schedule(tasks, robots, TRAVEL, 0.).by_task()['c']
    # Nearest pair, each to its nearer slot; the dwell starts when the last one arrives.
    assert item.robots == {'r1': 0, 'r2': 1}
    assert math.isclose(item.start, 4.7) and math.isclose(item.finish, 14.7)
    assert plan_schedule(tasks, robots[:1], TRAVEL, 0.) is None


def brute_force_makespan(tasks, robots, departure=0.):
    """Exhaustive reference over all orders and all robot choices (tiny instances only)."""
    best = math.inf
    names = [robot.name for robot in robots]
    for order in permutations(tasks):
        if any(value not in order[:order.index(name)] for name in order for value in tasks[name].depends_on):
            continue
        options = [list(permutations(names, tasks[name].robots_needed)) for name in order]
        for choice in product(*options):
            state = {robot.name: (robot.ready_at, robot.pose) for robot in robots}
            finish = {}
            for name, group in zip(order, choice):
                spec = tasks[name]
                ready = max([finish[value] for value in spec.depends_on] + [0.])
                arrivals = []
                for slot, robot in enumerate(group):
                    t0, pose = state[robot]
                    direct = t0+TRAVEL.time(pose, spec.slots[slot])
                    if direct < ready:
                        direct = max(t0+TRAVEL.time(pose, spec.staging[slot]), ready)+1.
                    arrivals.append(direct)
                finish[name] = max(arrivals)+spec.hold
                for slot, robot in enumerate(group):
                    state[robot] = (finish[name]+departure, tuple(spec.slots[slot][:2]))
            best = min(best, max(finish.values()))
    return best


def test_search_matches_brute_force_on_a_mixed_mission():
    tasks = dict([task('t2', 2, 6), task('t1', 0, 9, after=['t2']), task('t3', 6, 9, after=['t2']),
                  task('tc', 3, 3, 'cooperative', after=['t1', 't3'])])
    robots = [RobotSpec('r1', (0, 0), 0.), RobotSpec('r2', (5, 0), 0.), RobotSpec('r3', (8, 8), 0.)]
    schedule = plan_schedule(tasks, robots, TRAVEL, 0.)
    assert schedule.complete
    assert math.isclose(schedule.makespan, brute_force_makespan(tasks, robots), rel_tol=1e-9)


def test_committed_tasks_keep_their_robots():
    tasks = dict([task('a', 0, 5), task('b', 10, 5)])
    robots = [RobotSpec('r1', (10, 0), 0.), RobotSpec('r2', (0, 0), 0.)]
    # r1 already drives to a: it must finish a before taking anything else.
    schedule = plan_schedule(tasks, robots, TRAVEL, 0., fixed={'a': {'r1': 0}}, reservations={'r1': ['a']})
    assert schedule.by_task()['a'].robots == {'r1': 0}
    assert schedule.by_task()['b'].robots == {'r2': 0}


def test_fixed_assignments_must_use_distinct_valid_slots_and_reachable_robots():
    spec = task('cooperative', 5, 5, 'cooperative')[1]
    robots = {'left': (.25, .25), 'right': (.75, .25)}
    assert list(slot_assignments(spec, robots, TRAVEL, {'missing': 0, 'right': 1})) == []
    assert list(slot_assignments(spec, robots, TRAVEL, {'left': 0, 'right': 0})) == []
    assert list(slot_assignments(spec, robots, TRAVEL, {'left': 0})) == []


def test_reservations_keep_multiple_committed_tasks_in_robot_order():
    tasks = dict([task('a', 0, 5), task('b', 0, 10), task('c', 10, 5)])
    robots = [RobotSpec('r1', (0, 0), 0.), RobotSpec('r2', (10, 0), 0.)]
    schedule = plan_schedule(
        tasks, robots, TRAVEL, 0.,
        fixed={'a': {'r1': 0}, 'b': {'r1': 0}},
        reservations={'r1': ['a', 'b']})
    assert schedule is not None
    assignments = schedule.by_task()
    assert assignments['a'].robots == {'r1': 0}
    assert assignments['b'].robots == {'r1': 0}
    assert assignments['a'].finish <= assignments['b'].start
    assert assignments['c'].robots == {'r2': 0}


def test_completed_prerequisites_and_priorities():
    tasks = dict([task('b', 0, 5, after=['a']), task('c', 0, -5, priority=5), task('d', 0, -5.0001)])
    robots = [RobotSpec('r1', (0, 0), 0.)]
    schedule = plan_schedule(tasks, robots, TRAVEL, 100., done={'a': 90.})
    order = [item.task for item in sorted(schedule.assignments, key=lambda item: item.start)]
    # Equal makespan either way: the higher priority target is rescued first.
    assert order.index('c') < order.index('d')
    assert all(item.start >= 100. for item in schedule.assignments)


def load_reference_grid():
    raw = (PACKAGE/'maps/rescue_reference.pgm').read_bytes()
    header = raw.split(maxsplit=4)
    width, height = int(header[1]), int(header[2])
    image = np.frombuffer(header[4], dtype=np.uint8)[:width*height].reshape(height, width)
    data = np.where(image < 128, 100, 0)[::-1]  # map_server: first PGM row is the top.
    return OccupancyGrid(data, .025, (-.25, -.25, 0.))


def wall_grid(*, unknown=False):
    data = np.zeros((20, 20), dtype=np.int16)
    data[:, 10] = -1 if unknown else 100
    return OccupancyGrid(data, .05)


def test_unknown_routes_remain_distinct_from_proven_disconnection():
    unknown = TravelModel(wall_grid(unknown=True), speed=1., overhead=0.)
    disconnected = TravelModel(wall_grid(), speed=1., overhead=0.)
    start, goal = (.25, .25), (.75, .25)
    assert unknown.estimate(start, goal)[0] == Reachability.UNKNOWN
    assert math.isfinite(unknown.time(start, goal))
    assert disconnected.estimate(start, goal) == (Reachability.DISCONNECTED, math.inf)


def test_cooperative_assignment_needs_two_reachable_robots():
    model = TravelModel(wall_grid(), speed=1., overhead=0.)
    spec = TaskSpec('cooperative', 'C', 'cooperative',
                    [[.75, .2, 0.], [.85, .3, 0.]], [[.75, .6, 0.], [.85, .6, 0.]], 10.)
    poses = {'left': (.25, .25), 'right': (.75, .25)}
    assert list(slot_assignments(spec, poses, model)) == []


def test_travel_model_follows_corridors_on_the_reference_map():
    model = TravelModel(load_reference_grid(), speed=1., overhead=0.)
    # Start zone to the C1 stand side: the wall at x~3.4 forces a detour through the top opening.
    start, goal = (1.0, 0.65), (4.5, 1.4)
    straight = math.dist(start, goal)
    assert model.distance(start, goal) > straight+2.
    assert math.isclose(model.distance(start, (1.5, 0.65)), .5, abs_tol=.1)
