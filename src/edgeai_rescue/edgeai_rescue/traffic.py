"""Short, map-frame spatial reservations for Part 2. Distances are in metres."""
from dataclasses import dataclass
import math

import numpy as np

from .geometry import Pose2D, polygon_at, polygons_overlap


def projection(points, position):
    """Project onto a polyline, preferring the earlier segment in a tie."""
    edges = np.diff(points, axis=0)
    lengths = np.linalg.norm(edges, axis=1)
    along = np.clip(np.sum((position - points[:-1]) * edges, axis=1) / lengths**2, 0, 1)
    candidates = points[:-1] + along[:, None] * edges
    index = np.argmin(np.sum((position - candidates)**2, axis=1))
    return candidates[index], index, lengths[:index].sum() + along[index] * lengths[index]


class DirectedPath:
    """Track the remaining route, including cusps where travel direction changes."""

    def __init__(self, path, headings):
        points = np.asarray(path, dtype=float).reshape(-1, 2)
        # Keep the outbound heading at a repeated path vertex.
        keep = np.r_[np.linalg.norm(np.diff(points, axis=0), axis=1) > 1e-8, True] if len(points) else []
        self.points = points[keep]
        self.pose_indices = np.flatnonzero(keep)
        self.headings = np.asarray(headings)[keep]
        self.last_position = None

    @property
    def first_pose_index(self):
        """Original waypoint at the start of the current segment."""
        return int(self.pose_indices[0])

    def clip(self, position, horizon):
        position = np.asarray(position, dtype=float)
        if len(self.points) > 1:
            # At a cusp the same location may occur twice with different gears.
            # Search the reachable prefix, then discard the traversed portion.
            search = self.points
            if self.last_position is not None:
                search = clip_route(search, 2*math.dist(position, self.last_position) + .10)
            foot, index, _ = projection(search, position)
            next_vertex = index + 1
            if np.linalg.norm(foot - self.points[next_vertex]) < 1e-8:
                self.points = self.points[next_vertex:]
                self.pose_indices = self.pose_indices[next_vertex:]
                self.headings = self.headings[next_vertex:]
            else:
                self.points = np.vstack((foot, self.points[next_vertex:]))
                self.pose_indices = self.pose_indices[index:]
                self.headings = self.headings[index:]
        self.last_position = position.copy()
        points = np.vstack((position, self.points))
        row = clip_route(points, horizon)
        if len(row) == 1:
            return row, np.empty(0, dtype=bool)
        edges = np.diff(points, axis=0)
        angles = np.r_[self.headings[0], self.headings[:-1]]
        backing = (edges * np.column_stack((np.cos(angles), np.sin(angles)))).sum(axis=1) < 0.
        return row, backing[np.linalg.norm(edges, axis=1) > 1e-8][:len(row)-1]


def clip_route(points, horizon):
    """Keep the original vertices through the clipped endpoint."""
    lengths = np.linalg.norm(np.diff(points, axis=0), axis=1)
    distinct = lengths > 1e-8
    points = points[np.r_[True, distinct]]
    knots = np.r_[0., np.cumsum(lengths[distinct])]
    if knots[-1] <= horizon:
        return points
    end = [np.interp(horizon, knots, points[:, axis]) for axis in (0, 1)]
    return np.vstack((points[knots < horizon-1e-8], end))


def granted_prefix(row, granted_count, requested_count):
    """Clip the centerline at the last accepted axle of the evenly spaced chain."""
    if not granted_count:
        return row[:0]
    if granted_count == requested_count:
        return row
    length = np.linalg.norm(np.diff(row, axis=0), axis=1).sum()
    return clip_route(row, length*(granted_count-1)/(requested_count-1))


def first_contact(boxes, obstacles):
    """First touching sample in path order, with the owner of the obstacle."""
    if not len(boxes) or not obstacles:
        return len(boxes), ''
    names, polygons = zip(*obstacles)
    lo = np.asarray([p.min(axis=0) for p in polygons])
    hi = np.asarray([p.max(axis=0) for p in polygons])
    boxes_array = np.asarray(boxes)
    candidates = ((boxes_array.max(axis=1)[:, None] >= lo) &
                  (boxes_array.min(axis=1)[:, None] <= hi)).all(axis=2)
    for i, j in np.argwhere(candidates):
        if polygons_overlap(boxes[i], polygons[j]):
            return int(i), names[j]
    return len(boxes), ''


def corridors_overlap(first, second):
    index, _ = first_contact(first, [('peer', box) for box in second])
    return index < len(first)


def follows_route(follower, leader, lookahead, width):
    """Find a leader ahead on the follower's route, including around a turn."""
    approach = clip_route(follower, lookahead)
    departure = clip_route(leader, width)
    if len(approach) < 2 or len(departure) < 2:
        return False
    front, _, start = projection(approach, departure[0])
    ahead, _, end = projection(approach, departure[-1])
    half_width = width / 2
    progress = end - start
    # Both leader samples must lie near the same directed stretch. A crossing
    # can be close at one point while making little progress along that stretch.
    return (start >= half_width
            and math.dist(front, departure[0]) <= half_width
            and math.dist(ahead, departure[-1]) <= half_width
            and progress > 0
            and progress >= .5 * math.dist(departure[0], departure[-1]))


class Standstill:
    """Continuous quiet odometry, in simulation seconds; missing evidence is unknown."""
    def __init__(self):
        self.stamp = self.since = self.anchor = None

    def observe(self, stamp, pose, linear, angular):
        if not math.isfinite(stamp):
            self.stamp = self.since = self.anchor = None
            return
        if self.stamp is not None and (stamp < self.stamp or stamp-self.stamp > .35):
            self.since = self.anchor = None
        self.stamp = stamp
        if not all(math.isfinite(x) for x in (*pose, linear, angular)) or abs(linear) > .003 or abs(angular) > .01:
            self.since = self.anchor = None
        elif (self.anchor is None or math.dist(pose[:2], self.anchor[:2]) > .005
              or abs(math.remainder(pose[2]-self.anchor[2], math.tau)) > .01):
            self.since, self.anchor = stamp, pose

    def duration(self, now):
        if self.since is None or not 0 <= now-self.stamp <= .35:
            return -1.
        return self.stamp - self.since


@dataclass
class Decision:
    state: str
    blocker: str = ''

    @property
    def waiting(self):
        return self.state in ('yielding', 'blocked', 'clearing')


class Reservations:
    """Grant collision-free prefixes and decide which robots can move."""

    def __init__(self, robots, settings, footprint, offset):
        order = settings.get('priority_order', list(robots))
        if len(set(order)) != len(order) or set(robots) - set(order):
            raise ValueError('traffic.priority_order must include each participating robot once')
        self.order = [name for name in order if name in robots]
        self.horizon = float(settings.get('lookahead', .60))
        self.spacing = float(settings.get('spacing', .20))
        self.stall_time = float(settings.get('stall_seconds', 3.))
        self.body_swap_time = float(settings.get('body_swap_seconds', .35))
        self.swap_lookahead = float(settings.get('swap_lookahead', .20))
        positive_settings = (self.horizon, self.spacing, self.stall_time, self.swap_lookahead, self.body_swap_time)
        if not all(math.isfinite(value) and value > 0 for value in positive_settings):
            raise ValueError('Traffic distances and stall time must be finite and positive')
        # Nav2 plans for the drive axle. The occupied rectangle is expressed
        # about that same frame, including the caster behind the axle.
        self.body = np.asarray(footprint) - [offset, 0.]
        margin = float(settings.get('footprint_margin', .08))
        front_margin = float(settings.get('front_margin', margin))
        rear_margin = float(settings.get('rear_margin', 0.))
        if not all(math.isfinite(v) and v >= 0. for v in (margin, front_margin, rear_margin)):
            raise ValueError('Traffic footprint margins must be finite and nonnegative')
        rear, right = self.body.min(0) - [rear_margin, margin]
        front, left = self.body.max(0) + [front_margin, margin]
        self.envelope = np.array([[rear, right], [front, right], [front, left], [rear, left]])
        self.width = left - right
        # This diameter fits inside the padded body about its drive axle.
        # It bounds the step so neighbors also overlap when their headings differ.
        axle_inset = min(-rear, front, -right, left)
        if axle_inset <= 0.:
            raise ValueError('The drive axle must lie inside the traffic footprint')
        self.spacing = min(self.spacing, 2 * axle_inset)
        self.reset()

    def reset(self):
        self.rectangles = {}
        self.granted_rows = {}
        self.swaps = []
        self.exchange_origins = {}
        self.watch = {}
        self.clear_ticks = {}
        self.last_update = None
        self.decisions = {}
        self.ranks = list(self.order)

    def path_rectangles(self, row, yaw, reverse):
        """Stamp one fixed-size body at the axle and at arc-length samples up to the endpoint."""
        rectangles = [polygon_at(Pose2D(*row[0], yaw), self.envelope)]
        if len(row) == 1:
            return rectangles
        edges = np.diff(row, axis=0)
        lengths = np.linalg.norm(edges, axis=1)
        knots = np.r_[0., np.cumsum(lengths)]
        count = max(1, math.ceil(knots[-1] / self.spacing - 1e-9))
        distances = np.linspace(0., knots[-1], count + 1)[1:]
        legs = np.minimum(np.searchsorted(knots[1:], distances, side='right'), len(edges)-1)
        for distance, i in zip(distances, legs):
            axle = row[i] + (distance-knots[i]) / lengths[i] * edges[i]
            angle = math.atan2(edges[i, 1], edges[i, 0])
            if reverse[i]:
                angle += math.pi
            rectangles.append(polygon_at(Pose2D(*axle, angle), self.envelope))
        return rectangles

    def resolve(self, requested, bodies, order):
        decisions, grants = {}, {}
        higher_grants = []
        for name in order:
            if name not in requested:
                decisions[name] = Decision('parked')
                continue
            boxes = requested[name]
            reservation_index, owner = first_contact(boxes, higher_grants)
            peer_bodies = [(peer, bodies[peer]) for peer in order if peer != name and peer in bodies]
            body_index, peer = first_contact(boxes, peer_bodies)
            # Keep the safe prefix for arbitration and RViz. The robot can
            # move only if its entire requested lookahead is clear.
            first_conflict = min(reservation_index, body_index)
            grants[name] = boxes[:first_conflict]
            higher_grants.extend((name, box) for box in grants[name])
            if peer and body_index <= reservation_index:
                decisions[name] = Decision('blocked', peer)
            elif owner:
                decisions[name] = Decision('yielding', owner)
            else:
                decisions[name] = Decision('moving')
        return decisions, grants

    def update(self, now, rows, poses, swap_clear, stopped_for, reverse, *, routes):
        """Arbitrate requests and try a handoff only after a measured standstill."""
        requested = {r: self.path_rectangles(row, poses[r][2], reverse[r]) for r, row in rows.items()}
        bodies = {r: polygon_at(Pose2D(*pose), self.body) for r, pose in poses.items()}
        order = list(self.ranks)
        if not rows and all(stopped_for.get(r, -1.) >= self.body_swap_time for r in order):
            order = list(self.order)
            self.swaps.clear()
        for winner, promoted in self.swaps.copy():
            quiet_time = min(stopped_for.get(winner, -1.), stopped_for.get(promoted, -1.))
            if quiet_time >= self.body_swap_time and not corridors_overlap(
                requested.get(winner, ()), requested.get(promoted, ())
            ):
                self.swaps.remove((winner, promoted))
                winner_rank, promoted_rank = order.index(winner), order.index(promoted)
                order[winner_rank], order[promoted_rank] = order[promoted_rank], order[winner_rank]
        # Protect the handoff at its actual location. Two robots can keep
        # requesting the same lane long after the promoted car has cleared it.
        self.exchange_origins = {
            pair: origin for pair, origin in self.exchange_origins.items()
            if pair in self.swaps and pair[1] in bodies and polygons_overlap(origin, bodies[pair[1]])
            and corridors_overlap(requested.get(pair[0], ()), requested.get(pair[1], ()))
        }
        decisions, grants = self.resolve(requested, bodies, order)
        # A lower-ranked robot may be yielding to a grant or physically
        # obstructing the higher-ranked robot's route.
        pairs = {(decision.blocker, robot) for robot, decision in decisions.items()
                 if decision.state == 'yielding'}
        pairs.update((robot, decision.blocker) for robot, decision in decisions.items()
                     if decision.state == 'blocked' and decision.blocker in rows
                     and order.index(robot) < order.index(decision.blocker))
        self.watch = {pair: start for pair, start in self.watch.items() if pair in pairs}
        for winner, waiter in sorted(pairs, key=lambda p: order.index(p[1])):
            pair = winner, waiter
            start = self.watch.setdefault(pair, now)
            # Let an existing exchange clear its crossing before either
            # participant can be promoted again by a different stopped pair.
            if any(winner in active or waiter in active for active in self.exchange_origins):
                continue
            contact, body_owner = first_contact(requested[winner], [(waiter, bodies[waiter])])
            # A touching sample is clipped out of the grant, including when
            # it is the very first blocked sample.
            touches_body = bool(body_owner) and contact <= len(grants[winner])
            delay = min(self.stall_time, self.body_swap_time) if touches_body else self.stall_time
            if min(now-start, stopped_for.get(winner, -1.), stopped_for.get(waiter, -1.)) < delay:
                continue
            # A local grant can stop short of the leader's body. Look farther
            # along the candidate's route before letting it go first.
            follower_route = np.vstack((rows[waiter][0], routes[waiter]))
            leader_route = np.vstack((rows[winner][0], routes[winner]))
            if follows_route(follower_route, leader_route, 2*self.horizon + self.width, self.width):
                continue
            escape = clip_route(rows[waiter], self.swap_lookahead)
            if len(escape) == 1:
                continue
            proposed = self.path_rectangles(escape, poses[waiter][2], reverse[waiter])
            occupied = any(polygons_overlap(box, body) for box in proposed
                           for r, body in bodies.items() if r != waiter)
            claimed = any(corridors_overlap(proposed, boxes) for r, boxes in grants.items() if r not in pair)
            if occupied or claimed or not swap_clear(waiter, [bodies[waiter], *proposed]):
                continue
            i, j = order.index(winner), order.index(waiter)
            trial = order.copy()
            trial[i], trial[j] = trial[j], trial[i]
            revised, revised_grants = self.resolve(requested, bodies, trial)
            if revised[waiter].state != 'moving':
                continue
            order, decisions, grants = trial, revised, revised_grants
            # A new stopped pair can exchange ranks even if one participant
            # previously helped someone else. Retire that old exchange without
            # renumbering its (potentially moving) third participant.
            self.swaps = [active for active in self.swaps if winner not in active and waiter not in active]
            self.swaps.append(pair)
            self.exchange_origins[pair] = bodies[waiter]
            break
        self.rectangles = grants
        self.granted_rows = {r: granted_prefix(rows[r], len(boxes), len(requested[r]))
                             for r, boxes in grants.items()}
        for name, decision in decisions.items():
            previous = self.decisions.get(name)
            if decision.state == 'moving' and previous and previous.waiting:
                self.clear_ticks[name] = self.clear_ticks.get(name, 0) + int(now != self.last_update)
                if self.clear_ticks[name] < 3:
                    decisions[name] = Decision('clearing', previous.blocker)
            else:
                self.clear_ticks.pop(name, None)
        self.last_update = now
        self.ranks, self.decisions = order, decisions
        return decisions
