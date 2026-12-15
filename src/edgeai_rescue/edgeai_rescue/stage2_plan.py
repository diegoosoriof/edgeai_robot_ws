"""Prepare Stage 2 assignments on Edge from a frozen Stage 1 submission.

This is a static proposal. Live localization, navigation and traffic checks
are still required at dispatch. No robot connection or motion is initiated.
"""

import math
from itertools import combinations
from pathlib import Path

import numpy as np

from .geometry import Pose2D, polygon_at, polygons_overlap, validate_goals
from .scheduler import RobotSpec, TaskSpec, TravelModel, plan_schedule
from .stage1_handoff import read_stage1


# Conservative Part 2 planning radius enclosing the padded hardware footprint.
RADIUS = .32
FOOTPRINT = ((-.23, -.175), (.20, -.175), (.20, .175), (-.23, .175))
GOAL_SEPARATION = 2 * RADIUS + .08
RESCUE_RADII = {'single_rescue': .50, 'cooperative_rescue': .70}
HOLD_SECONDS = 10.


class _MapTravel(TravelModel):
    """Only allow scheduler legs that have an inflated, known-free route."""

    def __init__(self, grid):
        super().__init__(grid, inflation=RADIUS, resolution=grid.resolution)
        border = math.ceil(RADIUS / self.cell)
        self.blocked[:border, :] = self.blocked[-border:, :] = True
        self.blocked[:, :border] = self.blocked[:, -border:] = True

    def disconnected(self, start, goal):
        # The generic model allows unproven legs with a detour estimate.
        # For a frozen map, require an actual finite distance field entry.
        source, _ = self._free_cell(start)
        return source is None or not math.isfinite(self._field(goal)[source])

    def usable_start(self, pose):
        if not self._component_at(pose):
            return False, False
        cell, distance = self._free_cell(pose)
        if cell is None or distance > RADIUS:
            return False, False
        # Parked robots can appear as obstacles in Dopey's map. Allow a
        # nearby route origin only across observed free space. Flag it so a
        # live navigator can recheck clearance before leaving the start.
        start = self._cell(pose)
        samples = np.linspace(start, cell, 1 + 2 * math.ceil(distance / self.cell))
        rows, cols = np.rint(samples).astype(int).T
        return bool(self.known_free[rows, cols].all()), cell != start


def _candidates(travel, target, robots, reserved, parked):
    """Sample clear approach poses facing the detected floor projection."""
    x, y = target['center']
    radius = RESCUE_RADII[target['type']]
    for distance in (radius - .08, .35, radius - .05):
        for i in range(-12, 12):
            angle = i * math.tau / 24
            pose = (x - distance * math.cos(angle), y - distance * math.sin(angle), angle)
            if not travel.grid.pose_is_free(Pose2D(*pose), FOOTPRINT, padding=.015):
                continue
            cell = travel._cell(pose)
            if travel.blocked[cell] or any(math.dist(pose[:2], other[:2]) < GOAL_SEPARATION for other in reserved):
                continue
            footprint = polygon_at(Pose2D(*pose), FOOTPRINT)
            if any(polygons_overlap(footprint, other, clearance=.08) for other in parked):
                continue
            # A stand or wall can occupy the marker itself. Reject positions
            # separated from it by another obstacle or an unexplored strip.
            samples = np.linspace(pose[:2], (x, y), 1 + math.ceil(2 * distance / travel.cell))
            if any(not travel._component_at(p) for p in samples if math.dist(p, (x, y)) > .10):
                continue
            # Reuse one distance field per robot instead of one per sample.
            costs = {robot.name: float(travel._field(robot.pose)[cell]) for robot in robots}
            costs = {name: cost for name, cost in costs.items() if math.isfinite(cost)}
            if costs:
                yield pose, costs


def _approaches(travel, target, robots, reserved, parked):
    needed = target['robots_required']
    if len(robots) < needed:
        return None
    candidates = list(_candidates(travel, target, robots, reserved, parked))
    if needed == 1:
        best = min(candidates, key=lambda item: min(item[1].values()), default=None)
        return [best[0]] if best else None
    # Keep both parking positions distinct and reachable by distinct robots.
    # Select the pair with the earliest estimated joint arrival.
    score, best = math.inf, None
    for (first, costs1), (second, costs2) in combinations(candidates, 2):
        if math.dist(first[:2], second[:2]) < GOAL_SEPARATION:
            continue
        for a, distance1 in costs1.items():
            for b, distance2 in costs2.items():
                if a != b and max(distance1, distance2) < score:
                    score, best = max(distance1, distance2), [first, second]
    return best


def plan_submission(submission: Path, *, live_poses=None) -> dict:
    """Return a JSON-ready allocation with times relative to the Stage 2 start."""
    grid, snapshot = read_stage1(Path(submission))
    if live_poses is not None:
        if set(live_poses) != set(snapshot['robots']):
            raise ValueError('Live roster does not match the submission')
        for name, point in live_poses.items():
            if (snapshot['robots'][name]['status'] != 'localized' or len(point) != 3
                    or not all(map(math.isfinite, point))):
                raise ValueError(f'Cannot plan from the live pose of {name}')
            snapshot['robots'][name]['pose'] = dict(zip(('x', 'y', 'yaw'), point))
    if not grid.origin.finite or not math.isfinite(grid.resolution):
        raise ValueError('Invalid map origin or resolution')
    if min(grid.data.shape) * grid.resolution <= 2 * RADIUS:
        raise ValueError('The map is too small for a robot footprint')
    travel = _MapTravel(grid)
    robots, excluded, checks, parked = [], {}, [], []
    for name, item in sorted(snapshot['robots'].items()):
        if item['status'] != 'localized':
            excluded[name] = item['status']
            continue
        pose = tuple(item['pose'][key] for key in ('x', 'y', 'yaw'))
        usable, check = travel.usable_start(pose)
        if not usable:
            excluded[name] = 'No nearby clear departure in known space'
            parked.append(polygon_at(Pose2D(*pose), FOOTPRINT))
            continue
        if check:
            checks.append(name)
        robots.append(RobotSpec(name, pose, 0.))

    specs, skipped, reserved = {}, {}, []
    for name, target in sorted(snapshot['targets'].items()):
        slots = _approaches(travel, target, robots, reserved, parked)
        if not slots:
            skipped[name] = f"No clear approach for {target['robots_required']} distinct robot(s)"
            continue
        goals = dict(enumerate(slots))
        validate_goals({'center': target['center'], 'radius': RESCUE_RADII[target['type']],
                        'robots': list(goals), 'goals': goals}, grid, FOOTPRINT)
        reserved.extend(slots)
        kind = 'normal' if target['robots_required'] == 1 else 'cooperative'
        specs[name] = TaskSpec(name, name, kind, slots, [], HOLD_SECONDS)

    travel.prepare(reserved)
    schedule = plan_schedule(specs, robots, travel, now=0.)
    if schedule is None:
        raise ValueError('No complete assignment found for the reachable targets')
    tasks = []
    for assignment in sorted(schedule.assignments, key=lambda item: item.start):
        name = assignment.task
        target = snapshot['targets'][name]
        goals = {robot: dict(zip(('x', 'y', 'yaw'), specs[name].slots[slot]))
                 for robot, slot in assignment.robots.items()}
        tasks.append({'target_id': name, 'marker_id': target['id'], 'type': target['type'],
                      'center': target['center'], 'robots_required': target['robots_required'],
                      'radius_m': RESCUE_RADII[target['type']], 'hold_s': HOLD_SECONDS, 'goals': goals,
                      'estimated_start_s': assignment.start, 'estimated_finish_s': assignment.finish})
    queues = schedule.queues()
    return {'schema_version': 1, 'map_revision': snapshot['map_revision'], 'frame_id': snapshot['frame_id'],
            'tasks': tasks, 'skipped': skipped, 'excluded_robots': excluded, 'start_checks': checks,
            'queues': {name: queues.get(name, []) for name in sorted(snapshot['robots'])},
            'estimated_duration_s': schedule.makespan}
