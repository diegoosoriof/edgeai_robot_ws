"""Find a stationary robot's global pose from a laser scan and occupancy grid."""

import math

import cv2
import numpy as np


def rotation(yaw):
    cosine, sine = math.cos(yaw), math.sin(yaw)
    return np.array([[cosine, sine], [-sine, cosine]])


class ScanMap:
    """Search the surveyed free space, then refine and check competing matches."""

    def __init__(self, cells, resolution, *, mapped_robots=False):
        self.resolution = resolution
        self.known = cells >= 0
        self.free = (cells >= 0) & (cells < 20)
        self.occupied = cells >= 65
        self.distance = cv2.distanceTransform((~self.occupied).astype(np.uint8),
                                              cv2.DIST_L2, cv2.DIST_MASK_PRECISE) * resolution
        clearance = cv2.distanceTransform(self.free.astype(np.uint8),
                                         cv2.DIST_L2, cv2.DIST_MASK_PRECISE) * resolution
        self.start_space = clearance >= .16
        if mapped_robots:
            # A stationary robot can appear as an obstacle in a peer's SLAM map.
            # Its own lidar should match the geometry beyond its footprint.
            near_free = cv2.distanceTransform((~self.free).astype(np.uint8),
                                              cv2.DIST_L2, cv2.DIST_MASK_PRECISE) * resolution
            self.start_space = near_free <= .27
        step = max(1, round(.10 / resolution))
        y, x = np.where(self.start_space[::step, ::step])
        self.candidates = (np.column_stack((x, y)) * step + .5) * resolution

    def _sample(self, positions, vectors, grid, outside):
        indices = np.floor((positions[:, None] + vectors[None]) / self.resolution).astype(np.int32)
        x, y = indices[..., 0], indices[..., 1]
        height, width = grid.shape
        inside = (0 <= x) & (x < width) & (0 <= y) & (y < height)
        return np.where(inside, grid[np.clip(y, 0, height - 1), np.clip(x, 0, width - 1)], outside)

    def _score(self, positions, angle, hits, clear):
        matrix = rotation(angle)
        distance = self._sample(positions, hits @ matrix, self.distance, .28)
        collisions = self._sample(positions, clear @ matrix, self.occupied, False)
        score = np.minimum(distance, .28).mean(axis=1) + .55 * collisions.mean(axis=1)
        return score, (distance < .12).mean(axis=1)

    @staticmethod
    def _distinct(candidates, distance, angle, limit):
        distinct = []
        for sample in sorted(candidates, key=lambda item: item[0]):
            _, x, y, yaw, _ = sample
            if all(math.hypot(x - other[1], y - other[2]) >= distance
                   or abs(math.remainder(yaw - other[3], math.tau)) >= angle for other in distinct):
                distinct.append(sample)
                if len(distinct) == limit:
                    break
        return distinct

    def locate(self, hits, laser_origin, min_support=.60):
        """Return x, y and yaw relative to the grid origin, or None if ambiguous."""
        if len(hits) < 28 or not len(self.candidates) or not np.any(self.occupied):
            return None
        clear = np.concatenate([laser_origin + (hits - laser_origin) * fraction
                                for fraction in (.3, .6, .84)])
        clear = clear[np.linalg.norm(clear - laser_origin, axis=1) >= .27]
        if not len(clear):
            return None
        coarse = []
        for angle in np.linspace(-math.pi, math.pi, 72, endpoint=False):
            scores, support = self._score(self.candidates, angle, hits, clear)
            for index in np.argpartition(scores, min(11, len(scores) - 1))[:12]:
                coarse.append((scores[index], *self.candidates[index], angle, support[index]))
        refined = []
        for candidate in self._distinct(coarse, .19, .20, 42):
            sample = self._refine(candidate, hits, clear, .045, 2, math.radians(3))
            refined.append(self._refine(sample, hits, clear, .016, 2, math.radians(1)))
        refined = self._check_free_rays(refined, hits, laser_origin)
        best, *other = self._distinct(refined, .30, .30, 2)
        if best[4] < min_support or best[0] > .15 or (other and other[0][0] - best[0] < .013):
            return None
        return best[1:4]

    def _check_free_rays(self, candidates, hits, origin):
        # A scan can end near the right walls while crossing another wall on
        # the way there. Check the whole free segment for the shortlisted poses.
        directions = hits - origin
        ranges = np.linalg.norm(directions, axis=1)
        steps = np.arange(.27, ranges.max() - .09, .03)
        rays, indices = np.nonzero(steps < ranges[:, None] - .09)
        if not len(rays):
            return candidates
        samples = origin + directions[rays] * (steps[indices] / ranges[rays])[:, None]
        checked = []
        for score, x, y, angle, support in candidates:
            position = np.array([[x, y]])
            vectors = samples @ rotation(angle)
            occupied = self._sample(position, vectors, self.occupied, False)[0]
            known = self._sample(position, vectors, self.known, False)[0]
            conflicts = np.bincount(rays[occupied], minlength=len(ranges)) >= 2
            checked.append((score + .37 * conflicts.mean() + .08 * (~known).mean(), x, y, angle, support))
        return checked

    def _refine(self, candidate, hits, clear, spacing, steps, angle_step):
        offsets = np.arange(-steps, steps + 1) * spacing
        positions = np.array([candidate[1] + x for x in offsets for _ in offsets])
        positions = np.column_stack((positions, np.tile(candidate[2] + offsets, len(offsets))))
        free = self._sample(positions, np.zeros((1, 2)), self.start_space, False)[:, 0]
        best = candidate
        for delta in np.arange(-steps, steps + 1) * angle_step:
            angle = candidate[3] + delta
            scores, support = self._score(positions, angle, hits, clear)
            index = np.argmin(np.where(free, scores, np.inf))
            if free[index] and scores[index] < best[0]:
                best = (scores[index], *positions[index], angle, support[index])
        return best
