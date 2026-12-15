"""Dispatch frozen Stage 2 queues and arbitrate the Nav2 paths at the Edge barrier."""

import math
from collections import deque
from dataclasses import dataclass

import numpy as np

from .part2_link import LEASE, ROSTER, check_state, finite, ident
from .reservation_clearance import decode_clearance
from .stage2_plan import FOOTPRINT, HOLD_SECONDS, RESCUE_RADII
from .traffic import DirectedPath, Reservations, first_contact
from .verification import MeasuredVelocity


_MAX_AGE_NS = 500_000_000
# An earlier response may still permit movement while the next response is
# in transit. Keep its actual corridor reserved through the local watchdog.
_LEASE_NS = round(LEASE * 1e9)
_STATIONARY = {'max_age': .5, 'max_linear_speed': .01, 'max_angular_speed': .02}


@dataclass
class _Action:
    goal: dict
    status: str = 'IDLE'
    accepted_ns: int | None = None
    route_id: int = 0
    advertised: list | None = None
    path: DirectedPath | None = None
    waiting_since: int | None = None

    def observe(self, robot, state, now_ns):
        status, goal_id = state['status'], state['goal_id']
        if status == 'IDLE' and self.status == 'IDLE' and goal_id is None:
            if now_ns - self.goal['id'] > 2_000_000_000:
                raise RuntimeError(f'{robot} did not acknowledge the navigation goal')
            return
        if goal_id != self.goal['id']:
            raise ValueError(f'{robot} reported the wrong navigation goal')
        if status in ('FAILED', 'REJECTED', 'CANCELED'):
            raise RuntimeError(f'{robot} goal {goal_id} ended with {status}')
        progress = ('IDLE', 'PENDING', 'ACTIVE', 'SUCCEEDED')
        if status not in progress[1:] or progress.index(status) < progress.index(self.status):
            raise ValueError(f'{robot} reported invalid navigation progress')
        self.status = status
        if status in ('ACTIVE', 'SUCCEEDED') and self.accepted_ns is None:
            self.accepted_ns = now_ns
        if status == 'SUCCEEDED':
            return
        if status != 'ACTIVE' or state['route'] is None:
            # An explicitly withdrawn path must not be replayed. A new
            # advertisement from the BT will carry a higher route ID.
            self.path = self.advertised = None
            if self.waiting_since is None:
                self.waiting_since = now_ns
            if now_ns - self.waiting_since > 10_000_000_000:
                raise RuntimeError(f'{robot} timed out waiting for a Nav2 path')
            return
        self.waiting_since = None
        route = state['route']
        if route['id'] < self.route_id or (route['id'] == self.route_id and self.path is None):
            raise ValueError(f'{robot} reported a stale route')
        points = route['poses']
        if route['id'] == self.route_id:
            if points != self.advertised:
                raise ValueError(f'{robot} changed a route without replacing its ID')
            return  # Keep the directed cursor through re-advertisements and reversing cusps.
        if (math.dist(points[0][:2], state['pose'][:2]) > .35
                or math.dist(points[-1][:2], self.goal['pose'][:2]) > .12):
            raise ValueError(f'{robot} path endpoints do not match its pose and goal')
        self.route_id = route['id']
        self.advertised = [p.copy() for p in points]
        values = np.asarray(points, dtype=float)
        self.path = DirectedPath(values[:, :2], values[:, 2])


class Dispatcher:
    """One explicitly started run. Any failure permanently withdraws every grant."""

    def __init__(self, plan, *, started_ns=None):
        """Use only the assignments produced for this map, including the idle roster."""
        if started_ns is not None and not ident(started_ns):
            raise ValueError('Invalid Part 2 start time')
        self.tasks = {task['target_id']: task for task in plan['tasks']}
        if (not self.tasks or len(self.tasks) != len(plan['tasks']) or plan['frame_id'] != 'map'
                or set(plan['queues']) != set(ROSTER)):
            raise ValueError('Expected a non-empty four-robot map-frame plan with distinct targets')
        self.queues = {robot: deque() for robot in ROSTER}
        self.results = {'run_id': plan['run_id'], 'map_revision': plan['map_revision'], 'started_ns': started_ns,
                        'elapsed_s': 0., 'tasks': {}, 'skipped': plan.get('skipped', {})}
        for name, task in self.tasks.items():
            goals = task['goals']
            required = {'single_rescue': 1, 'cooperative_rescue': 2}.get(task['type'])
            if (len(goals) != required or task['robots_required'] != required
                    or task['radius_m'] != RESCUE_RADII[task['type']] or task['hold_s'] != HOLD_SECONDS
                    or not goals.keys() <= self.queues.keys() or goals.keys() & plan.get('excluded_robots', {}).keys()):
                raise ValueError(f'Invalid assignment for {name}')
            for robot, goal in goals.items():
                if not all(finite(goal[key]) for key in ('x', 'y', 'yaw')) or not (
                        math.dist((goal['x'], goal['y']), task['center']) <= task['radius_m']):
                    raise ValueError(f'Invalid approach pose for {name}')
                self.queues[robot].append(name)
            self.results['tasks'][name] = {
                'robots': list(goals), 'state': 'QUEUED', 'dispatched_s': None, 'arrived_s': {},
                'hold_started_s': None, 'held_s': 0., 'completed_s': None,
            }
        if any(list(queue) != plan['queues'][r] for r, queue in self.queues.items()):
            raise ValueError('Inconsistent per-robot task queues')
        self.policy = Reservations(ROSTER, {'spacing': .10, 'rear_margin': .08}, FOOTPRINT, 0.)
        self.done = False
        self.actions = {}
        self.retiring = {}
        self.stamps = {}
        self.inside_since = {}
        self.leases = deque()
        self.last_tick = self.last_goal = 0

    def _seconds(self, stamp):
        return (stamp - self.results['started_ns']) / 1e9

    def _observe(self, now_ns, states):
        if (not ident(now_ns) or now_ns <= self.last_tick
                or now_ns < (self.results['started_ns'] or 0)):
            raise ValueError('Invalid or non-advancing Edge clock')
        if self.last_tick and now_ns - self.last_tick > _MAX_AGE_NS:
            raise ValueError('Edge lost a fleet observation interval')
        self.last_tick = now_ns
        if self.results['started_ns'] is None:
            self.results['started_ns'] = now_ns
        self.results['elapsed_s'] = self._seconds(now_ns)
        if set(states) != set(ROSTER):
            raise ValueError('Missing or unexpected member of the four-robot fleet')
        for robot, state in states.items():
            check_state(state)
            stamp = state['stamp_ns']
            if (not state['ready'] or not 0 <= now_ns - stamp <= _MAX_AGE_NS
                    or stamp < self.stamps.get(robot, 0)):
                raise ValueError(f'{robot} has stale or invalid telemetry')
            if state['route'] is not None and state['status'] != 'ACTIVE':
                raise ValueError(f'{robot} reported a path without an active goal')
            if robot in self.stamps and stamp - self.stamps[robot] > _MAX_AGE_NS:
                # Even if the latest observation is fresh, an intervening
                # source gap cannot be counted towards a continuous hold.
                if robot in self.actions:
                    self.inside_since.pop(self.actions[robot].goal['target_id'], None)
            self.stamps[robot] = stamp
            if robot in self.actions:
                self.actions[robot].observe(robot, state, now_ns)
            elif state['status'] == 'IDLE' and state['goal_id'] is None and state['route'] is None:
                self.retiring.pop(robot, None)
            elif robot in self.retiring:
                retired_id, since = self.retiring[robot]
                if (state['status'] != 'SUCCEEDED' or state['goal_id'] != retired_id
                        or now_ns - since > 2_000_000_000):
                    raise RuntimeError(f'{robot} did not retire the previous goal')
            else:
                raise ValueError(f'{robot} reported an unexpected action')

    def _assign(self, now_ns):
        for name, task in self.tasks.items():
            result = self.results['tasks'][name]
            if result['state'] != 'QUEUED':
                continue
            if any(r in self.retiring or self.queues[r][0] != name for r in task['goals']):
                continue
            result.update(state='NAVIGATING', dispatched_s=self._seconds(now_ns))
            for robot, point in task['goals'].items():
                self.last_goal = max(now_ns, self.last_goal + 1)
                self.actions[robot] = _Action({'id': self.last_goal, 'target_id': name,
                                               'pose': [point[k] for k in ('x', 'y', 'yaw')]})

    def _verify(self, now_ns, states):
        for name, task in self.tasks.items():
            result = self.results['tasks'][name]
            if result['state'] not in ('NAVIGATING', 'HOLDING'):
                continue
            eligible = True
            times, quiet_since = [], []
            for robot in task['goals']:
                state = states[robot]
                if self.actions[robot].status != 'SUCCEEDED':
                    eligible = False
                    continue
                result['arrived_s'].setdefault(robot, self._seconds(now_ns))
                stamp = state['stamp_ns']
                speed = MeasuredVelocity(stamp / 1e9, state['linear'], abs(state['angular']))
                if (stamp < self.actions[robot].accepted_ns or not speed.stationary(now_ns / 1e9, _STATIONARY)
                        or state['stopped_s'] < 0
                        or math.dist(state['pose'][:2], task['center']) > task['radius_m']):
                    eligible = False
                    continue
                times.append(stamp)
                quiet_since.append(stamp - round(min(state['stopped_s'], HOLD_SECONDS + 1.) * 1e9))
            if not eligible:
                self.inside_since.pop(name, None)
                result.update(state='NAVIGATING', held_s=0., hold_started_s=None)
                continue
            # Intersect the actual source-time intervals. The last robot to
            # arrive starts the hold and the oldest observation bounds its end.
            # A brief movement between network updates resets local stopped_s.
            since = max(self.inside_since.setdefault(name, now_ns), max(quiet_since))
            self.inside_since[name] = since
            end = min(times)
            result.update(state='HOLDING', held_s=max(0., (end - since) / 1e9), hold_started_s=self._seconds(since))
            if end - since >= round(task['hold_s'] * 1e9):
                result.update(state='COMPLETED', completed_s=self._seconds(end))
                for robot in task['goals']:
                    self.queues[robot].popleft()
                    self.retiring[robot] = (self.actions.pop(robot).goal['id'], now_ns)

    def _commands(self, now_ns, states):
        poses = {r: state['pose'] for r, state in states.items()}
        # A conflicting speed sample vetoes a reported standstill. Match
        # traffic.Standstill on the robot, including for priority exchanges.
        stopped = {r: state['stopped_s'] if state['linear'] <= .003 and abs(state['angular']) <= .01 else -1.
                   for r, state in states.items()}
        rows, reverse, routes = {}, {}, {}
        for robot, action in self.actions.items():
            if (action.status == 'ACTIVE' and action.path is not None
                    and states[robot]['stamp_ns'] > action.goal['id']):
                rows[robot], reverse[robot] = action.path.clip(poses[robot][:2], self.policy.horizon)
                routes[robot] = action.path.points

        def swap_clear(name, polygons):
            # Only the promoted robot's current costmap can support a handoff.
            grid = decode_clearance(states[name].get('clearance'), poses[name], now_ns)
            return grid is not None and all(grid.polygon_is_free(box) for box in polygons)

        decisions = self.policy.update(now_ns / 1e9, rows, poses, swap_clear, stopped, reverse, routes=routes)
        while self.leases and self.leases[0][0] <= now_ns:
            self.leases.popleft()
        commands = {}
        for robot, decision in decisions.items():
            action = self.actions.get(robot)
            traffic, permit = decision.state, None
            if robot in rows:
                if traffic == 'moving':
                    boxes = self.policy.rectangles[robot]
                    obstacles = [(r, box) for _, r, old in self.leases if r != robot for box in old]
                    if first_contact(boxes, obstacles)[1]:
                        traffic = 'clearing'
                    else:
                        self.leases.append((now_ns + _LEASE_NS, robot, boxes))
                permit = {'route_id': action.route_id, 'first_pose': action.path.first_pose_index,
                          'granted': traffic == 'moving'}
            commands[robot] = {'goal': action.goal if action else None, 'permit': permit, 'traffic': traffic}
        return commands

    def tick(self, now_ns, states):
        """Advance one fleet barrier. Never issue or renew a permit after a terminal state."""
        if self.done or 'error' in self.results:
            raise RuntimeError('This dispatch session has already terminated')
        try:
            self._observe(now_ns, states)
            self._verify(now_ns, states)
            self._assign(now_ns)
            self.done = not any(self.queues.values())
            return self._commands(now_ns, states)
        except (KeyError, TypeError, ValueError, RuntimeError, OverflowError) as exc:
            self.results['error'] = str(exc)
            for task in self.results['tasks'].values():
                if task['state'] != 'COMPLETED':
                    task['state'] = 'STOPPED'
            raise RuntimeError(f'Part 2 dispatch stopped: {exc}') from exc
