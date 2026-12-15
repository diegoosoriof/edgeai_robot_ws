"""Rehearse physical Stage 2 rounds with synthetic Nav2 and odometry samples."""

import json
import math
from types import SimpleNamespace

from edgeai_rescue.part2_dispatch import Dispatcher
from edgeai_rescue.reservation_clearance import decode_clearance, encode_clearance

import pytest


START = 1_798_900_000_000_000_000
ROSTER = ('robot1', 'robot2', 'robot3', 'robot4')


def _task(name, goals, center):
    count = len(goals)
    return {'target_id': name, 'marker_id': 1, 'center': center, 'robots_required': count,
            'type': 'single_rescue' if count == 1 else 'cooperative_rescue',
            'radius_m': .5 if count == 1 else .7, 'hold_s': 10.,
            'goals': {robot: {'x': x, 'y': y, 'yaw': 0.} for robot, (x, y) in goals.items()}}


def _plan(*tasks):
    return {'run_id': '20261212T181313Z_cae08c9c', 'map_revision': 'a'*64, 'frame_id': 'map',
            'tasks': list(tasks), 'queues': {r: [t['target_id'] for t in tasks if r in t['goals']] for r in ROSTER}}


NORMAL = _task('S1', {'robot1': (1., 0.)}, [1., .3])
PAIR = _task('C1', {'robot2': (-.4, 3.), 'robot3': (.4, 3.)}, [0., 3.])


class Fleet:
    """Supply the four local measurements provided by a real barrier."""

    def __init__(self, *tasks):
        """Start all four stationary local agents."""
        self.dispatch = Dispatcher(_plan(*tasks))
        self.now = START
        self.states = {r: {'ready': True, 'stamp_ns': START, 'linear': 0., 'angular': 0., 'stopped_s': 20.,
                           'status': 'IDLE', 'goal_id': None, 'pose': [0., 3. * i, 0.], 'route': None}
                       for i, r in enumerate(ROSTER)}

    def tick(self, dt=.1, ages=None):
        """Return the next command for each robot."""
        self.now += round(dt * 1e9)
        for robot, state in self.states.items():
            state['stamp_ns'] = self.now - round((ages or {}).get(robot, 0.) * 1e9)
        self.commands = self.dispatch.tick(self.now, self.states)
        json.dumps(self.commands, allow_nan=False)
        return self.commands

    def send_route(self, robot, route_id=100, via=()):
        """Respond with an active action and its matching route."""
        goal = self.commands[robot]['goal']
        state = self.states[robot]
        state.update(status='ACTIVE', goal_id=goal['id'], route={
            'id': route_id, 'goal_id': goal['id'], 'poses': [state['pose'].copy(), *via, goal['pose'].copy()]})

    def arrive(self, robot):
        """Report a Nav2 success at the requested pose."""
        goal = self.commands[robot]['goal']
        self.states[robot].update(status='SUCCEEDED', goal_id=goal['id'], pose=goal['pose'].copy(), route=None)


def test_concurrent_assignments_wait_for_overlapping_holds_and_idle_ack():
    """Never split a pair, redispatch a successful goal or skip a retiring worker."""
    next_pair = _task('C2', {'robot1': (-.4, 6.), 'robot2': (.4, 6.)}, [0., 6.])
    f = Fleet(NORMAL, PAIR, next_pair)
    first = f.tick()
    assert [first[r]['goal']['target_id'] for r in ROSTER[:3]] == ['S1', 'C1', 'C1']
    assert len({first[r]['goal']['id'] for r in ROSTER[:3]}) == 3
    assert first['robot4']['goal'] is None
    assert all(c['permit'] is None for c in first.values())
    f.send_route('robot3')
    f.arrive('robot1')
    f.arrive('robot2')
    f.tick()
    for _ in range(50):
        assert f.tick()['robot2']['goal'] == first['robot2']['goal']
    outcomes = f.dispatch.results['tasks']
    assert outcomes['C1']['held_s'] == 0.
    f.arrive('robot3')
    f.tick()
    for _ in range(49):
        f.tick()
    assert f.commands['robot1']['goal'] is None
    assert outcomes['S1']['completed_s'] == pytest.approx(10.1)
    assert outcomes['C1']['held_s'] == pytest.approx(4.9)
    f.states['robot1'].update(status='IDLE', goal_id=None)
    for _ in range(51):
        assert f.tick()['robot1']['goal'] is None
    assert outcomes['C1']['completed_s'] == pytest.approx(15.2)
    assert f.tick()['robot2']['goal'] is None
    f.states['robot2'].update(status='IDLE', goal_id=None)
    f.states['robot3'].update(status='IDLE', goal_id=None)
    commands = f.tick()
    assert [commands[r]['goal']['target_id'] for r in ROSTER[:2]] == ['C2', 'C2']
    assert commands['robot1']['goal']['id'] > first['robot1']['goal']['id']
    f.arrive('robot1')
    f.arrive('robot2')
    for _ in range(101):
        f.tick()
    assert f.dispatch.done
    assert all(c['goal'] is None and c['permit'] is None for c in f.commands.values())
    assert all(item['state'] == 'COMPLETED' for item in outcomes.values())
    json.dumps(f.dispatch.results, allow_nan=False)
    with pytest.raises(RuntimeError, match='terminated'):
        f.tick()


@pytest.mark.parametrize('bad', [
    {'pose': [0., 2.2, 0.]}, {'linear': .02}, {'angular': -.03}, {'stopped_s': -1.}, {'stopped_s': 0.},
])
def test_hold_resets_on_motion_outside_radius_or_interrupted_odometry(bad):
    """Use the common interval of measured standstill even with uneven sensor clocks."""
    f = Fleet(PAIR)
    f.tick()
    f.arrive('robot2')
    f.arrive('robot3')
    for _ in range(100):
        f.tick()
    outcome = f.dispatch.results['tasks']['C1']
    assert outcome['held_s'] == pytest.approx(9.9)
    f.states['robot2'].update(bad)
    f.tick()
    assert not f.dispatch.done and outcome['held_s'] == 0.
    f.arrive('robot2')
    f.states['robot2'].update(linear=0., angular=0., stopped_s=20.)
    for _ in range(99):
        f.tick()
    f.tick(ages={'robot3': .05})
    assert not f.dispatch.done
    f.tick()
    assert f.dispatch.done


def test_hold_uses_slowest_source_not_edge_elapsed_time():
    """Two robots must be verifiably stationary at the same time for a full ten seconds."""
    f = Fleet(PAIR)
    f.tick()
    f.arrive('robot2')
    f.arrive('robot3')
    f.tick()
    for _ in range(100):
        f.tick(ages={'robot3': .07})
    assert f.dispatch.results['tasks']['C1']['held_s'] == pytest.approx(9.93)
    assert not f.dispatch.done
    f.tick()
    assert f.dispatch.done


def test_route_withdrawal_replacement_and_cursor_advancement():
    """A pending action never releases motion. A replan gets a new reservation."""
    f = Fleet(NORMAL)
    goal = f.tick()['robot1']['goal']
    f.states['robot1'].update(goal_id=goal['id'], status='PENDING')
    assert f.tick()['robot1']['permit'] is None
    f.states['robot1']['status'] = 'ACTIVE'
    assert f.tick()['robot1']['permit'] is None
    f.send_route('robot1', via=([.2, 0., 0.], [.4, 0., 0.], [.6, 0., 0.]))
    assert f.tick()['robot1']['permit'] == {'route_id': 100, 'granted': True, 'first_pose': 0}
    f.states['robot1']['pose'][0] = .45
    assert f.tick()['robot1']['permit']['first_pose'] == 2
    f.states['robot1']['route'] = None
    assert f.tick()['robot1']['permit'] is None
    f.send_route('robot1', route_id=101)
    assert f.tick()['robot1']['permit'] == {'route_id': 101, 'granted': True, 'first_pose': 0}
    f.arrive('robot1')
    assert f.tick()['robot1']['permit'] is None


def test_intersecting_paths_and_old_lease_block_until_clear():
    """Protect an outstanding permit while the prior winner's withdrawal is in transit."""
    crossing = _task('S2', {'robot2': (.6, .6)}, [.6, .9])
    f = Fleet(NORMAL, crossing)
    f.states['robot2']['pose'] = [.6, -.65, 1.57]
    f.tick()
    for robot in ROSTER[:2]:
        f.send_route(robot)
    grants = f.tick()
    assert grants['robot1']['permit']['granted']
    assert grants['robot2']['traffic'] == 'yielding'
    assert not grants['robot2']['permit']['granted']
    f.states['robot1']['route'] = None
    for _ in range(3):
        assert not f.tick()['robot2']['permit']['granted']
    assert f.tick()['robot2']['permit']['granted']


def test_parked_body_blocks_even_after_the_stall_interval():
    """An idle robot has no path, but its physical footprint remains reserved."""
    f = Fleet(NORMAL)
    f.states['robot4']['pose'] = [.8, 0., 0.]
    f.tick()
    f.send_route('robot1')
    for _ in range(35):
        reply = f.tick()['robot1']
        assert reply['traffic'] == 'blocked' and not reply['permit']['granted']


@pytest.mark.parametrize('bad', [
    {'ready': False}, {'pose': [0., float('nan'), 0.]}, {'status': 'REJECTED'}, {'status': 'FAILED'},
    {'status': 'CANCELED'}, {'goal_id': 9}, {'linear': -1.}, {'goal_id': None, 'status': 'IDLE'},
])
def test_failures_latch_stop_even_after_grants(bad):
    """A terminal fault cannot be cleared by a later healthy packet."""
    f = Fleet(NORMAL)
    f.tick()
    f.send_route('robot1')
    assert f.tick()['robot1']['permit']['granted']
    f.states['robot1'].update(bad)
    with pytest.raises(RuntimeError):
        f.tick()
    assert f.dispatch.results['tasks']['S1']['state'] == 'STOPPED'
    with pytest.raises(RuntimeError, match='terminated'):
        f.tick()


@pytest.mark.parametrize('fault', ['missing', 'future', 'old', 'late', 'repeat', 'rollback'])
def test_all_four_fresh_observations_required(fault):
    """Check all four roster members even for one assignment."""
    f = Fleet(NORMAL)
    f.tick()
    f.send_route('robot1')
    f.tick()
    if fault == 'missing':
        f.states.pop('robot4')
    ages = {'future': -.01, 'old': .6, 'rollback': .15}
    with pytest.raises(RuntimeError):
        f.tick(dt={'late': .6, 'repeat': 0.}.get(fault, .1), ages={'robot4': ages.get(fault, 0.)})


@pytest.mark.parametrize('bad', [
    {'id': 99}, {'goal_id': 9}, {'poses': []}, {'poses': [[0., 0., 0.], [.9, 0., 0.]]},
    {'id': 101, 'poses': [[.8, 0., 0.], [1., 0., 0.]]},
    {'id': 101, 'poses': [[0., 0., 0.], [2., 0., 0.]]},
])
def test_stale_replayed_or_mismatched_paths_never_granted(bad):
    """An already permitted route ID cannot be rebound to different geometry."""
    f = Fleet(NORMAL)
    f.tick()
    f.send_route('robot1')
    f.tick()
    f.states['robot1']['route'].update(bad)
    with pytest.raises(RuntimeError):
        f.tick()


def test_refuse_plan_with_wrong_queue_or_hold():
    """The scheduling and verification contracts come from the frozen proposal."""
    plan = _plan(NORMAL, PAIR)
    plan['queues']['robot1'].append('C1')
    with pytest.raises(ValueError):
        Dispatcher(plan)
    with pytest.raises(ValueError):
        Dispatcher(_plan({**NORMAL, 'hold_s': .01}))


def test_operator_clock_includes_planning_but_hold_waits_for_postacceptance_samples():
    """Reject pre-acceptance odometry at the instant a goal succeeds."""
    f = Fleet(NORMAL)
    f.dispatch = Dispatcher(_plan(NORMAL), started_ns=START-5_000_000_000)
    f.tick()
    f.arrive('robot1')
    f.tick(ages={'robot1': .1})
    result = f.dispatch.results['tasks']['S1']
    assert result['dispatched_s'] == pytest.approx(5.1)
    assert result['hold_started_s'] is None
    f.tick()
    assert result['hold_started_s'] == pytest.approx(5.3)


def test_lost_goal_ack_is_terminal():
    """Do not wait forever after assigning a goal."""
    f = Fleet(NORMAL)
    f.tick()
    with pytest.raises(RuntimeError, match='acknowledge'):
        for _ in range(25):
            f.tick()


def test_replayed_path_after_withdrawal_stays_locked():
    """Only a genuinely new plan may resume once Nav2 withdraws a route."""
    f = Fleet(NORMAL)
    f.tick()
    f.send_route('robot1')
    f.tick()
    f.states['robot1']['route'] = None
    assert f.tick()['robot1']['permit'] is None
    f.send_route('robot1')
    with pytest.raises(RuntimeError, match='stale route'):
        f.tick()


def test_source_gap_resets_even_when_round_stamps_advance():
    """A fresh packet after a sensor gap cannot complete an interrupted hold."""
    f = Fleet(NORMAL)
    f.tick()
    f.arrive('robot1')
    for _ in range(99):
        f.tick()
    for i in range(1, 5):
        f.tick(ages={'robot1': .1*i})
    f.tick(dt=.2)
    assert not f.dispatch.done
    assert f.dispatch.results['tasks']['S1']['held_s'] == 0.


def _costmap(now_ns=START, resolution=.05, heading=0.):
    orientation = SimpleNamespace(x=0., y=0., z=math.sin(heading/2.), w=math.cos(heading/2.))
    position = SimpleNamespace(x=-2.5, y=-2.5, z=0.)
    origin = SimpleNamespace(position=position, orientation=orientation)
    stamp = SimpleNamespace(sec=now_ns // 10**9, nanosec=now_ns % 10**9)
    return SimpleNamespace(header=SimpleNamespace(stamp=stamp, frame_id='map'),
                           info=SimpleNamespace(width=100, height=101, origin=origin, resolution=resolution),
                           data=[0] * 10100)


def test_crop_roundtrips_rotation_obstacles_and_unknown_outside_edges():
    """The compact costmap preserves world geometry without charging the inflation band twice."""
    msg = _costmap(heading=math.pi/2.)
    msg.data[5*100+10] = 100
    msg.data[6*100+10] = -1
    msg.data[7*100+10] = 99
    pose = [-2.775, -1.975, 1.]
    payload = json.dumps(encode_clearance(msg, pose, START), allow_nan=False)
    assert len(payload) < 1500
    grid = decode_clearance(json.loads(payload), pose, START+1_500_000_000)
    assert grid.blocked_at == 100
    assert grid.origin.yaw == pytest.approx(math.pi/2.)
    col, row = map(math.floor, grid.grid_points([pose[:2]])[0])
    assert grid.data[row:row+3, col].tolist() == [100, -1, 0]
    assert grid.data[0, 0] == -1
    assert grid.data[row-5, col] == 0 and grid.data[row-6, col] == -1


def test_maximum_clearance_message_is_bounded():
    """A high-resolution input still produces a small, uncompressed fixed-size crop."""
    msg = _costmap(resolution=1.4/192.)
    pose = [-2.4, -2.4, 0.]
    payload = encode_clearance(msg, pose, START)
    assert payload['side'] == 385
    assert len(json.dumps(payload)) < 51_000
    assert decode_clearance(payload, pose, START) is not None
    msg.info.resolution = .001
    assert encode_clearance(msg, pose, START) is None


@pytest.mark.parametrize('bad', [
    None, {}, {'frame_id': 'odom'}, {'stamp_ns': START+1}, {'stamp_ns': START-1_500_000_001},
    {'stamp_ns': True}, {'side': 100000}, {'side': '57'}, {'resolution': 0.}, {'resolution': float('nan')},
    {'origin': [0., 0., 0.]}, {'origin': [0., 0., float('nan')]}, {'cells': '!'}, {'cells': ''},
])
def test_bad_clearance_never_becomes_a_free_grid(bad):
    """Treat an absent or invalid optional crop as missing clearance."""
    pose = [0., 0., 0.]
    payload = encode_clearance(_costmap(), pose, START)
    if bad:
        bad = {**payload, **bad}
    assert decode_clearance(bad, pose, START) is None


def test_encoder_rejects_bad_source_data():
    """A map in a different frame, stale, malformed or missing cannot support a handoff."""
    pose = [0., 0., 0.]
    msg = _costmap()
    assert encode_clearance(None, pose, START) is None
    assert encode_clearance(msg, None, START) is None
    assert encode_clearance(msg, [10., 20., 0.], START) is None
    assert encode_clearance(msg, pose, START+1_500_000_001) is None
    assert encode_clearance(msg, pose, START-1) is None
    msg.header.frame_id = 'odom'
    assert encode_clearance(msg, pose, START) is None
    msg = _costmap()
    msg.info.width = 17
    assert encode_clearance(msg, pose, START) is None
    msg = _costmap()
    msg.info.origin.orientation.x = .02
    assert encode_clearance(msg, pose, START) is None
    msg = _costmap()
    msg.data[0] = 127
    assert encode_clearance(msg, pose, START) is None


@pytest.mark.parametrize(('case', 'expected'), [
    ('free', True), ('inflated', True), ('unknown', False), ('lethal', False),
    ('stale', False), ('absent', False), ('invalid', False), ('different_robot', False), ('moving', False),
])
def test_priority_exchange_requires_current_clearance_from_promoted_robot(case, expected):
    """Only the live costmap covering the proposed escape may support a measured standstill swap."""
    crossing = _task('S2', {'robot2': (.6, .6)}, [.6, .9])
    f = Fleet(NORMAL, crossing)
    f.states['robot2']['pose'] = [.6, -.65, math.pi/2.]
    f.tick()
    for robot in ROSTER[:2]:
        f.send_route(robot)
    for _ in range(29):
        assert not f.tick()['robot2']['permit']['granted']
    msg = _costmap(f.now if case != 'stale' else START)
    # This point is in the promoted robot's escape, beyond its current footprint.
    msg.data[45*100+62] = {'unknown': -1, 'lethal': 100, 'inflated': 99}.get(case, 0)
    pose = f.states['robot1' if case == 'different_robot' else 'robot2']['pose']
    packet = encode_clearance(msg, pose, f.now if case != 'stale' else START)
    if case == 'invalid':
        packet['cells'] = 'truncated'
    if case == 'moving':
        f.states['robot2']['linear'] = .05
    if case != 'absent':
        f.states['robot2']['clearance'] = packet
    for _ in range(8):
        result = f.tick()
        assert sum(result[r]['permit']['granted'] for r in ROSTER[:2]) <= 1
    assert bool(f.dispatch.policy.swaps) == expected
    assert result['robot2']['permit']['granted'] == expected
    assert result['robot1']['permit']['granted'] != expected
