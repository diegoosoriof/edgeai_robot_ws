"""Planar geometry shared by goal validation, peer obstacles and map checks."""

from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class Pose2D:
    x: float
    y: float
    yaw: float = 0.0

    @property
    def finite(self):
        return all(math.isfinite(value) for value in (self.x, self.y, self.yaw))


def shift_pose(values, forward):
    x, y, angle = values
    return [x+forward*math.cos(angle), y+forward*math.sin(angle), angle]


def polygon_at(pose, footprint, padding=0.0):
    vertices = np.asarray(footprint, dtype=float).copy()
    vertices += np.sign(vertices) * padding
    c, s = math.cos(pose.yaw), math.sin(pose.yaw)
    return vertices @ np.array([[c, s], [-s, c]]) + [pose.x, pose.y]


def polygons_overlap(first, second, clearance=0.0):
    first, second = np.asarray(first, dtype=float), np.asarray(second, dtype=float)
    for polygon in (first, second):
        for edge in np.roll(polygon, -1, axis=0) - polygon:
            normal = np.array([-edge[1], edge[0]])
            normal /= np.linalg.norm(normal)
            a, b = first @ normal, second @ normal
            if a.max() + clearance < b.min() or b.max() + clearance < a.min():
                return False
    return True


def perimeter_points(vertices, spacing=0.025):
    vertices = np.asarray(vertices)
    points = []
    for start, end in zip(vertices, np.roll(vertices, -1, axis=0)):
        for fraction in np.linspace(0, 1, max(2, math.ceil(np.linalg.norm(end-start)/spacing)), endpoint=False):
            points.append(start + fraction * (end-start))
    return np.asarray(points)


class OccupancyGrid:
    def __init__(self, data, resolution, origin=(0, 0, 0), blocked_at=65, unknown=-1):
        self.data = np.asarray(data)
        if self.data.ndim != 2 or resolution <= 0:
            raise ValueError('A 2D grid and positive resolution are required')
        self.resolution = float(resolution)
        self.origin = Pose2D(*origin)
        self.blocked_at, self.unknown = blocked_at, unknown

    def grid_points(self, world_points):
        xy = np.asarray(world_points) - [self.origin.x, self.origin.y]
        c, s = math.cos(self.origin.yaw), math.sin(self.origin.yaw)
        return xy @ np.array([[c, -s], [s, c]]) / self.resolution

    def pose_is_free(self, pose, footprint, padding=0.0):
        if not pose.finite:
            return False
        return self.polygon_is_free(polygon_at(pose, footprint, padding))

    def polygon_is_free(self, vertices):
        polygon = self.grid_points(vertices)
        # Include the adjacent cell on either side of an exact grid-line touch.
        lo = np.ceil(polygon.min(axis=0)).astype(int) - 1
        hi = np.floor(polygon.max(axis=0)).astype(int)
        height, width = self.data.shape
        if np.any(lo < 0) or hi[0] >= width or hi[1] >= height:
            return False
        patch = self.data[lo[1]:hi[1]+1, lo[0]:hi[0]+1]
        for dy, dx in np.argwhere((patch == self.unknown) | (patch >= self.blocked_at)):
            x, y = lo[0]+dx, lo[1]+dy
            cell = np.array([[x, y], [x+1, y], [x+1, y+1], [x, y+1]])
            if polygons_overlap(polygon, cell):
                return False
        return True


def validate_goals(target, grid, footprint):
    goals = {robot: Pose2D(*target['goals'][robot]) for robot in target['robots']}
    center = np.array(target['center'])
    for robot, pose in goals.items():
        if not pose.finite or np.linalg.norm([pose.x-center[0], pose.y-center[1]]) > target['radius']-.02:
            raise ValueError(f'{robot} goal is outside the rescue radius/margin')
        if not grid.pose_is_free(pose, footprint, padding=.015):
            raise ValueError(f'{robot} goal footprint collides with the map')
    values = list(goals.values())
    for index, first in enumerate(values):
        for second in values[index+1:]:
            if polygons_overlap(polygon_at(first, footprint), polygon_at(second, footprint), clearance=.08):
                raise ValueError('Cooperative goal footprints do not have enough separation')
    return goals


def target_slots(target):
    """Robot-independent rescue poses: explicit `slots`, else the FSM `goals` poses."""
    slots = target.get('slots') or list((target.get('goals') or {}).values())
    needed = 2 if target.get('type') == 'cooperative_rescue' else 1
    if len(slots) < needed:
        raise ValueError(f'Target {target.get("id")} needs {needed} rescue slot(s)')
    return [list(map(float, slot)) for slot in slots]


def staging_poses(target, grid=None, footprint=None, margin=.3, padding=.03):
    """Wait poses outside the rescue radius, one per slot, facing the slot.

    Prefer a straight approach along the slot's final heading. Try radial
    alternatives when that staging lane is occupied.
    """
    if target.get('staging'):
        return [list(map(float, pose)) for pose in target['staging']]
    center = np.asarray(target['center'], dtype=float)
    chosen = []
    for slot in target_slots(target):
        offset = np.asarray(slot[:2])-center
        base = math.atan2(offset[1], offset[0]) if np.linalg.norm(offset) > 1e-3 else slot[2]+math.pi
        heading = np.array([math.cos(slot[2]), math.sin(slot[2])])
        # Preserve lateral separation between cooperative slots; each robot
        # can enter by driving forward without swinging its tail at the wall.
        setback = target['radius'] + margin + offset @ heading
        straight = np.asarray(slot[:2]) - setback * heading
        candidates = [Pose2D(*straight, slot[2])]
        for extra in (0., .15, .3, .5):
            for step in range(0, 13):
                for sign in ((1,) if step == 0 else (1, -1)):
                    angle = base+sign*math.radians(15*step)
                    distance = target['radius']+margin+extra
                    x, y = center+distance*np.array([math.cos(angle), math.sin(angle)])
                    # Face the slot so entering is a short forward motion.
                    candidates.append(Pose2D(x, y, math.atan2(slot[1]-y, slot[0]-x)))
        pose = candidates[0]
        if grid is not None and footprint is not None:
            for candidate in candidates:
                if not grid.pose_is_free(candidate, footprint, padding) or any(
                        polygons_overlap(polygon_at(candidate, footprint), polygon_at(other, footprint),
                                         clearance=.08) for other in chosen):
                    continue
                pose = candidate
                break
            else:
                raise ValueError(f'No collision-free staging pose for target {target.get("id")}')
        chosen.append(pose)
    return [[float(pose.x), float(pose.y), float(pose.yaw)] for pose in chosen]
