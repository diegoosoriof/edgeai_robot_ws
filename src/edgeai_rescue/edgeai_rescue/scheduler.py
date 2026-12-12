"""Multi-robot task allocation minimizing the mission makespan.

The problem is a small precedence-constrained scheduling problem with
synchronized two-robot tasks (cooperative targets). It is solved by a
branch-and-bound search over topological task orders. For each order, every
task greedily receives the robot (or robot pair and slot permutation) that
finishes it earliest, given robot availability, travel time and prerequisite
completion. A robot whose prerequisites are still running waits at a staging
pose outside the rescue radius and enters as soon as they complete. Branches
whose partial makespan exceeds the best complete schedule are pruned. The
search is exhaustive for typical missions (fewer than ~8 tasks) and anytime
otherwise: it returns the best schedule found within the time budget.
"""

from collections import deque
from dataclasses import dataclass, field
from enum import Enum, auto
import heapq
from itertools import combinations, permutations
import math
import time

import numpy as np


class Reachability(Enum):
    REACHABLE = auto()      # The approximate planner found a route.
    UNKNOWN = auto()
    DISCONNECTED = auto()  # Even the optimistic uninflated map has no route.


NEIGHBORS = tuple((dr, dc) for dr in (-1, 0, 1) for dc in (-1, 0, 1) if dr or dc)


class TravelModel:
    """Travel-time estimates from shortest paths on the inflated occupancy grid.

    Distance fields are computed once per goal (rescue slot or staging pose)
    by 8-connected Dijkstra on a coarse grid and cached. Robots look up their
    own cell, so a new robot pose costs little. The uninflated grid proves
    disconnection only through known obstacles. Uncertain routes retain a
    finite estimate so the navigation planner can assess them.
    """

    def __init__(self, grid=None, speed=.25, overhead=4., inflation=.15, resolution=.05, detour=1.4):
        if speed <= 0:
            raise ValueError('Nominal speed must be positive')
        self.speed, self.overhead, self.detour = float(speed), float(overhead), float(detour)
        self.grid, self.fields = grid, {}
        if grid is None:
            return
        self.known_free = (grid.data != grid.unknown) & (grid.data < grid.blocked_at)
        self.components = self._components(self.known_free | (grid.data == grid.unknown))
        self.factor = max(1, round(resolution/grid.resolution))
        blocked = (grid.data == grid.unknown) | (grid.data >= grid.blocked_at)
        height, width = blocked.shape
        padded = np.ones((math.ceil(height/self.factor)*self.factor,
                          math.ceil(width/self.factor)*self.factor), dtype=bool)
        padded[:height, :width] = blocked
        coarse = padded.reshape(padded.shape[0]//self.factor, self.factor,
                                padded.shape[1]//self.factor, self.factor).any(axis=(1, 3))
        self.cell = grid.resolution*self.factor
        radius = math.ceil(inflation/self.cell)
        inflated = coarse.copy()
        rows, columns = coarse.shape
        for dy in range(-radius, radius+1):
            for dx in range(-radius, radius+1):
                if dx*dx+dy*dy > radius*radius:
                    continue
                shifted = np.zeros_like(coarse)
                shifted[max(dy, 0):rows+min(dy, 0), max(dx, 0):columns+min(dx, 0)] = \
                    coarse[max(-dy, 0):rows+min(-dy, 0), max(-dx, 0):columns+min(-dx, 0)]
                inflated |= shifted
        self.blocked = inflated

    @staticmethod
    def _components(passable):
        """Label components while allowing unknown cells and diagonal passage."""
        height, width = passable.shape
        labels = np.zeros(passable.shape, dtype=np.int32)
        component = 0
        for row, col in zip(*passable.nonzero()):
            if labels[row, col]:
                continue
            component += 1
            labels[row, col] = component
            queue = deque([(int(row), int(col))])
            while queue:
                r, c = queue.popleft()
                for dr, dc in NEIGHBORS:
                    nr, nc = r + dr, c + dc
                    if (0 <= nr < height and 0 <= nc < width
                            and passable[nr, nc] and not labels[nr, nc]):
                        labels[nr, nc] = component
                        queue.append((nr, nc))
        return labels

    def _component_at(self, point):
        column, row = np.floor(self.grid.grid_points([point[:2]])[0]).astype(int)
        height, width = self.known_free.shape
        if 0 <= row < height and 0 <= column < width and self.known_free[row, column]:
            return self.components[row, column]
        return 0

    def disconnected(self, start, goal):
        if self.grid is None:
            return False
        first, second = self._component_at(start), self._component_at(goal)
        return bool(first and second and first != second)

    def _cell(self, point):
        column, row = np.floor(self.grid.grid_points([point[:2]])[0]/self.factor).astype(int)
        return int(row), int(column)

    def _free_cell(self, point):
        """Nearest free coarse cell, so goals next to walls stay reachable."""
        row, column = self._cell(point)
        rows, columns = self.blocked.shape
        for ring in range(0, 8):
            best = None
            for dr in range(-ring, ring+1):
                for dc in range(-ring, ring+1):
                    if max(abs(dr), abs(dc)) != ring:
                        continue
                    r, c = row+dr, column+dc
                    if 0 <= r < rows and 0 <= c < columns and not self.blocked[r, c]:
                        distance = math.hypot(dr, dc)
                        if best is None or distance < best[0]:
                            best = (distance, (r, c))
            if best:
                return best[1], best[0]*self.cell
        return None, 0.

    def _field(self, goal):
        key = (round(goal[0], 3), round(goal[1], 3))
        if key not in self.fields:
            source, _ = self._free_cell(goal)
            distances = np.full(self.blocked.shape, np.inf)
            if source is not None:
                distances[source] = 0.
                queue = [(0., source)]
                rows, columns = self.blocked.shape
                steps = [(dr, dc, math.hypot(dr, dc)) for dr, dc in NEIGHBORS]
                while queue:
                    distance, (row, column) = heapq.heappop(queue)
                    if distance > distances[row, column]:
                        continue
                    for dr, dc, cost in steps:
                        r, c = row+dr, column+dc
                        if (0 <= r < rows and 0 <= c < columns and not self.blocked[r, c]
                                and distance+cost < distances[r, c]):
                            distances[r, c] = distance+cost
                            heapq.heappush(queue, (distance+cost, (r, c)))
            self.fields[key] = distances
        return self.fields[key]

    def prepare(self, goals):
        """Compute the distance fields of known goals ahead of planning."""
        if self.grid is not None:
            for goal in goals:
                self._field(goal)

    def estimate(self, start, goal):
        """Return reachability and a distance for allocation, never a path for motion."""
        straight = math.hypot(goal[0]-start[0], goal[1]-start[1])
        if self.disconnected(start, goal):
            return Reachability.DISCONNECTED, math.inf
        if self.grid is None:
            return Reachability.UNKNOWN, straight*self.detour
        cell, snap = self._free_cell(start)
        if cell is None:
            return Reachability.UNKNOWN, straight*self.detour
        value = self._field(goal)[cell]
        if not math.isfinite(value):
            return Reachability.UNKNOWN, straight*self.detour
        status = (Reachability.REACHABLE if self._component_at(start) and self._component_at(goal)
                  else Reachability.UNKNOWN)
        return status, 0. if straight < 1e-6 else max(straight, value*self.cell+snap)

    def distance(self, start, goal):
        return self.estimate(start, goal)[1]

    def time(self, start, goal):
        distance = self.distance(start, goal)
        # Already in place: no navigation leg is needed.
        return 0. if distance < .15 else self.overhead+distance/self.speed


@dataclass
class TaskSpec:
    id: str
    target: str
    kind: str                 # 'normal' or 'cooperative'
    slots: list               # Candidate poses. Choose one for normal or two for cooperative.
    staging: list             # Wait pose per slot, outside the rescue radius.
    hold: float               # Remaining dwell time.
    depends_on: list = field(default_factory=list)
    priority: int = 0
    failed_legs: dict = field(default_factory=dict)  # (robot, slot) -> failures for this task

    @property
    def robots_needed(self):
        return 2 if self.kind == 'cooperative' else 1


@dataclass
class RobotSpec:
    name: str
    pose: tuple               # (x, y[, yaw]) where the robot becomes free.
    ready_at: float           # Time at which it becomes free there.


@dataclass
class Assignment:
    task: str
    robots: dict              # robot -> slot index
    staged: dict              # robot -> waits at the staging pose first
    arrivals: dict            # robot -> estimated time inside its slot
    start: float              # Estimated dwell start (all robots in place, prerequisites done).
    finish: float


@dataclass
class Schedule:
    assignments: list
    makespan: float
    cost: float
    complete: bool            # True when the search was exhaustive.
    evaluated: int

    def queues(self):
        """Per-robot task order."""
        result = {}
        for item in sorted(self.assignments, key=lambda value: value.start):
            for robot in item.robots:
                result.setdefault(robot, []).append(item.task)
        return result

    def by_task(self):
        return {item.task: item for item in self.assignments}


def slot_assignments(task, poses, travel, fixed=None):
    """Yield distinct robot/slot pairings that the map has not ruled out.

    Fixed assignments are validated by the same constraints as searched
    assignments so stale, incomplete or duplicate-slot commitments cannot
    bypass the reachability and cooperative-pair checks.
    """
    eligible = {name: {slot for slot, goal in enumerate(task.slots)
                       if not travel.disconnected(pose, goal)}
                for name, pose in poses.items()}
    if fixed is not None:
        options = [tuple(fixed.items())]
    else:
        options = (tuple(zip(robots, slots))
                   for slots in combinations(range(len(task.slots)), task.robots_needed)
                   for robots in permutations(poses, task.robots_needed))
    for option in options:
        robots = [robot for robot, _ in option]
        slots = [slot for _, slot in option]
        if (len(option) != task.robots_needed or len(set(robots)) != task.robots_needed
                or any(type(slot) is not int for slot in slots)
                or len(set(slots)) != task.robots_needed):
            continue
        if all(slot in eligible.get(robot, ()) for robot, slot in option):
            yield option


def plan_schedule(tasks, robots, travel, now, done=None, fixed=None, reservations=None,
                  departure_time=0., time_budget=1.):
    """Best schedule for ``tasks`` (dict id -> TaskSpec) with ``robots`` (list of RobotSpec).

    ``done`` maps completed task ids to their finish times. ``fixed`` maps
    committed task ids to their ``{robot: slot}`` assignment and
    ``reservations`` gives each robot's committed tasks in order; a reserved
    robot only takes its next reserved task. Returns None when no feasible
    schedule exists (for example a cooperative task with one usable robot).
    """
    done, fixed, reservations = dict(done or {}), dict(fixed or {}), dict(reservations or {})
    names = [robot.name for robot in robots]
    for task in tasks.values():
        if task.robots_needed > len(names) or len(task.slots) < task.robots_needed:
            return None
        if any(value not in tasks and value not in done for value in task.depends_on):
            return None
    deadline = time.monotonic()+time_budget
    best = {'schedule': None, 'evaluated': 0, 'complete': True}
    cache = {}

    def leg(start, goal):
        key = (round(start[0], 3), round(start[1], 3), round(goal[0], 3), round(goal[1], 3))
        if key not in cache:
            cache[key] = travel.time(start, goal)
        return cache[key]

    def arrival(state, robot, task, slot, ready):
        ready_at, pose = state[robot]
        goal = task.slots[slot]
        duration = leg(pose, goal)
        direct = ready_at+duration
        if direct >= ready-1e-9:
            return direct, False
        staging = task.staging[slot]
        to_staging, to_slot = leg(pose, staging), leg(staging, goal)
        if not math.isfinite(to_staging + to_slot):
            return ready+duration, False
        return max(ready_at+to_staging, ready)+to_slot, True

    def assign(state, reserved, finish, task):
        ready = max([finish[value] for value in task.depends_on] + [now])
        poses = {name: state[name][1] for name in names
                 if not reserved.get(name) or (task.id in fixed and reserved[name][0] == task.id)}
        chosen = None
        for option in slot_assignments(task, poses, travel, fixed.get(task.id)):
            timing = {robot: arrival(state, robot, task, slot, ready) for robot, slot in option}
            start = max(value[0] for value in timing.values())
            failures = sum(task.failed_legs.get(pair, 0) for pair in option)
            key = (failures, start+task.hold, sum(value[0] for value in timing.values()), option)
            if chosen is None or key < chosen[0]:
                chosen = (key, option, timing, start)
        if chosen is None:
            return None
        _, option, timing, start = chosen
        return Assignment(task.id, dict(option), {robot: value[1] for robot, value in timing.items()},
                          {robot: value[0] for robot, value in timing.items()}, start, start+task.hold)

    def weight(task):
        return max(.1, 1.+task.priority)

    initial_state = {robot.name: (max(robot.ready_at, now), tuple(robot.pose[:2])) for robot in robots}
    initial_reserved = {robot: list(values) for robot, values in reservations.items() if values}

    def search(state, reserved, finish, scheduled, assignments, makespan, cost):
        if time.monotonic() > deadline:
            best['complete'] = False
            return
        current = best['schedule']
        if current is not None and (makespan, cost) >= (current.makespan, current.cost):
            return
        if len(scheduled) == len(tasks):
            best['evaluated'] += 1
            best['schedule'] = Schedule(list(assignments), makespan, cost, True, 0)
            return
        ready = [task for task_id, task in tasks.items() if task_id not in scheduled
                 and all(value in finish for value in task.depends_on)]
        # Explore promising branches first so pruning starts early.
        branches = []
        for task in ready:
            item = assign(state, reserved, finish, task)
            if item is not None:
                branches.append((item.finish-.01*task.priority, task.id, item))
        for _, task_id, item in sorted(branches, key=lambda value: (value[0], value[1])):
            task = tasks[task_id]
            next_state = dict(state)
            for robot, slot in item.robots.items():
                next_state[robot] = (item.finish+departure_time, tuple(task.slots[slot][:2]))
            next_reserved = dict(reserved)
            for robot in item.robots:
                if next_reserved.get(robot) and next_reserved[robot][0] == task_id:
                    next_reserved[robot] = next_reserved[robot][1:]
            next_finish = dict(finish)
            next_finish[task_id] = item.finish
            search(next_state, next_reserved, next_finish, scheduled | {task_id}, assignments+[item],
                   max(makespan, item.finish), cost+weight(task)*item.finish)

    search(initial_state, initial_reserved, done, frozenset(), [], now, 0.)
    schedule = best['schedule']
    if schedule is not None:
        schedule.complete = best['complete']
        schedule.evaluated = best['evaluated']
    return schedule
