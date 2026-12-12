"""Exercise the split Edge protocol and watchdog without starting ROS nodes."""

import json
from pathlib import Path
import socket
import subprocess
import sys
from threading import Event
import time
from types import SimpleNamespace

import numpy as np
import pytest

from edgeai_rescue.edge_client import NetworkFleetAdapter, NetworkRobotAdapter
from edgeai_rescue.edge_coordinator import NavigationGoal
from edgeai_rescue.edge_wire import (CommandConnection, Link, LinkError, MAX_FRAME, MAX_QUEUE, WIRE_VERSION, map_revision,
                                    unpack_backup, unpack_observation, unpack_progress)
from edgeai_rescue.gazebo_bridge import CommandLease, GazeboBridgeNode
from edgeai_rescue.geometry import OccupancyGrid, Pose2D


@pytest.fixture
def link_pair():
    left, right = socket.socketpair()
    bridge, edge = Link(left, 'robot2', 'map-hash', 'session'), Link(right, 'robot2', 'map-hash')
    try:
        bridge.send('hello')
        bridge.poll()
        assert edge.poll() == [('hello', {})]
        edge.send('hello')
        edge.poll()
        assert bridge.poll() == [('hello', {})]
        yield bridge, edge
    finally:
        bridge.close()
        edge.close()


def test_wire_rejects_replayed_sequence(link_pair):
    bridge, edge = link_pair
    frame = {'version': WIRE_VERSION, 'robot': 'robot2', 'map': 'map-hash', 'session': 'session',
             'seq': 2, 'kind': 'cancel', 'data': {'id': 1}}
    encoded = json.dumps(frame).encode() + b'\n'
    edge.socket.sendall(encoded)
    assert bridge.poll() == [('cancel', {'id': 1})]
    edge.socket.sendall(encoded)
    with pytest.raises(LinkError, match='sequence'):
        bridge.poll()


@pytest.mark.parametrize(('payload', 'reason'), [(b'x' * MAX_FRAME, 'too large'), (b'{invalid\n', 'Malformed JSON')],
                         ids=['oversized', 'malformed'])
def test_wire_bounds_partial_frames_and_rejects_malformed_json(link_pair, payload, reason):
    bridge, edge = link_pair
    edge.socket.sendall(payload)
    with pytest.raises(LinkError, match=reason):
        bridge.poll()


def test_wire_requires_same_map_and_run(link_pair):
    bridge, edge = link_pair
    edge.session = 'earlier-run'
    edge.send('cancel', id=1)
    edge.poll()
    with pytest.raises(LinkError, match='session'):
        bridge.poll()
    data = [[0, 100], [-1, 0]]
    a = OccupancyGrid(data, .025)
    b = OccupancyGrid(data, np.float32(.025))
    assert map_revision(a, 'map') == map_revision(b, 'map')
    assert map_revision(a, 'map') != map_revision(b, 'odom')
    assert map_revision(a, 'map') != map_revision(OccupancyGrid([[0, 0], [-1, 0]], .025), 'map')


def test_fleet_stop_before_handshake_follows_hello():
    left, right = socket.socketpair()
    with left, right:
        bridge = Link(left, 'robot2', 'map-hash', 'session')
        edge = Link(right, 'robot2', 'map-hash')
        peer = NetworkRobotAdapter(edge, lambda *args, **kwargs: None)
        peer.stop('robot2')
        assert not edge.outgoing
        bridge.send('hello')
        bridge.poll()
        peer.poll()
        edge.poll()
        assert bridge.poll() == [('hello', {}), ('stop', {'reason': 'Coordinator locked motion'})]


def test_wire_drains_a_burst_in_bounded_batches(link_pair):
    bridge, edge = link_pair
    expected = [('cancel', {'id': index + 1}) for index in range(MAX_QUEUE)]
    for kind, data in expected:
        edge.send(kind, **data)
    edge.poll()
    batches = [bridge.poll(3) for _ in expected]
    assert all(len(batch) <= 3 for batch in batches)
    assert [frame for batch in batches for frame in batch] == expected


@pytest.mark.parametrize('kind', ['state', 'progress'])
def test_tcp_worker_replaces_unsent_snapshot_without_reordering_commands(monkeypatch, kind):
    left, right = socket.socketpair()
    waiting, release = Event(), Event()
    poll = Link.poll

    def pause_worker(link, *args):
        if link.socket is left:
            waiting.set()
            release.wait(timeout=3.)
        return poll(link, *args)

    monkeypatch.setattr(Link, 'poll', pause_worker)
    bridge = CommandConnection(left, 'robot2', 'map-hash', 'session')
    edge = Link(right, 'robot2', 'map-hash')
    try:
        assert waiting.wait(timeout=3.)
        assert bridge.send('hello') == 1
        assert all(bridge.send(kind, clock=tick) == 2 for tick in range(MAX_QUEUE * 2))
        assert bridge.send('stop', reason='operator') == 3
        assert bridge.send(kind, clock=MAX_QUEUE * 2) == 4
        release.set()
        received = []
        deadline = time.monotonic() + 3.
        while len(received) < 4 and time.monotonic() < deadline:
            received.extend(edge.poll())
            time.sleep(.005)
        assert received == [('hello', {}), (kind, {'clock': MAX_QUEUE * 2 - 1}),
                            ('stop', {'reason': 'operator'}), (kind, {'clock': MAX_QUEUE * 2})]
    finally:
        release.set()
        bridge.close()
        bridge.join()
        edge.close()


def test_wall_clock_lease_expires_while_simulation_clock_is_constant():
    lease = CommandLease(10.)
    lease.states.append((2, 10.1))
    progress = {'seen': 2, 'clock': 3., 'state': 'EXECUTING', 'moving_robots': ['robot2'],
                'active': {'S1': ['robot2']}, 'run_id': 'run'}
    lease.renew(progress, 10.2)
    with pytest.raises(LinkError, match='replayed'):
        lease.renew(progress, 10.3)
    assert lease.alive(11.1)
    assert not lease.alive(11.21)
    lease.states.append((3, 11.22))
    with pytest.raises(LinkError, match='Expired'):
        lease.renew({**progress, 'seen': 3}, 11.23)


def test_delayed_progress_does_not_renew_the_bridge_lease():
    lease = CommandLease(10.)
    lease.states.append((2, 10.1))
    bridge = SimpleNamespace(lease=lease, max_gap=.5,
                             config={'robots': {'robot2': {}}, 'targets': {}})
    progress = {'seen': 2, 'clock': 3., 'state': 'EXECUTING', 'moving_robots': ['robot2'],
                'active': {}, 'run_id': 'run'}
    deadline = lease.deadline
    GazeboBridgeNode.handle_frame(bridge, 'progress', progress, 3.6, 10.2)
    assert lease.deadline == deadline and lease.progress is None
    with pytest.raises(LinkError, match='Wrong simulation epoch'):
        GazeboBridgeNode.handle_frame(bridge, 'progress', {**progress, 'clock': 3.7}, 3.6, 10.2)
    fresh = {**progress, 'clock': 3.6}
    GazeboBridgeNode.handle_frame(bridge, 'progress', fresh, 3.6, 10.2)
    assert lease.deadline == 11.2 and lease.progress == fresh


def test_bridge_rejects_unarmed_goals_and_ignores_duplicate_command_ids():
    dispatched, events = [], []
    lease = CommandLease(10.)
    lease.states.append((2, 10.1))
    bridge = SimpleNamespace(robot='robot2', config={'map_frame': 'map'}, armed=False, fault=None, lease=lease,
                             adapter=SimpleNamespace(pending=None, in_flight=False, dispatch=dispatched.append),
                             last_goal=0, run_id='run', record=lambda event, **values: events.append(event))
    goal = {'seen': 2, 'id': 1, 'frame': 'map', 'pose': [1.4, 4.1, 0.], 'label': 'S1'}
    with pytest.raises(LinkError, match='authorization'):
        GazeboBridgeNode.handle_frame(bridge, 'goal', goal, 2., 10.2)
    bridge.armed = True
    GazeboBridgeNode.handle_frame(bridge, 'goal', goal, 2., 10.2)
    GazeboBridgeNode.handle_frame(bridge, 'goal', goal, 2., 10.3)
    assert len(dispatched) == 1
    assert events == ['command_rx', 'duplicate_goal_ignored']


def test_bridge_reconnect_creates_a_fresh_disarmed_session():
    left, right = socket.socketpair()
    with left, right:
        bridge = SimpleNamespace(
            link=None, listener=SimpleNamespace(accept=lambda: (left, None)),
            revision='map-hash', robot='robot2', run_id='previous-session',
            armed=True, fault='previous fault', last_goal=6, config={'map_frame': 'map'},
            record=lambda *args, **kwargs: None,
        )
        GazeboBridgeNode.accept(bridge, 10.)
        assert bridge.link.session == bridge.run_id != 'previous-session'
        assert not bridge.armed and bridge.fault is None and bridge.last_goal == 0
        try:
            goal = {'seen': 2, 'id': 1, 'frame': 'map', 'pose': [1.4, 4.1, 0.], 'label': 'S1'}
            with pytest.raises(LinkError, match='authorization'):
                GazeboBridgeNode.handle_frame(bridge, 'goal', goal, 2., 10.1)
        finally:
            bridge.link.close()
            bridge.link.join()


def test_bridge_backup_is_bounded_and_uses_the_same_session_authorization():
    dispatched = []
    lease = CommandLease(10.)
    lease.states.append((2, 10.1))
    bridge = SimpleNamespace(robot='robot2', config={'map_frame': 'map', 'executor': {'departure_distance': .4}},
                             armed=False, fault=None, lease=lease, last_goal=0, traffic_enabled=False,
                             run_id='run', record=lambda *args, **kwargs: None,
                             adapter=SimpleNamespace(pending=None, in_flight=False, dispatch=dispatched.append))
    command = {'seen': 2, 'id': 1, 'frame': 'map', 'distance': .4}
    with pytest.raises(LinkError, match='Invalid departure'):
        unpack_backup({**command, 'distance': .41}, 'robot2', 'map', .4)
    with pytest.raises(LinkError, match='authorization'):
        GazeboBridgeNode.handle_frame(bridge, 'backup', command, 2., 10.2)
    bridge.armed = True
    GazeboBridgeNode.handle_frame(bridge, 'backup', command, 2., 10.2)
    goal, = dispatched
    assert (goal.robot, goal.id, goal.distance) == ('robot2', 1, .4)


def test_report_validation_rejects_nonfinite_pose():
    observation = {'stamp': 1., 'frame': 'map', 'available': True, 'localized': True,
                   'pose': [float('nan'), 0., 0.], 'tf_stamp': 1., 'pose_stamp': 1.,
                   'scan_stamp': 1., 'xy_variance': .001, 'yaw_variance': .001, 'velocity': None}
    with pytest.raises(LinkError, match='pose'):
        unpack_observation(observation, None)


def test_progress_rejects_duplicate_cooperative_participants():
    progress = {'seen': 2, 'clock': 3., 'state': 'EXECUTING', 'moving_robots': ['robot2'],
                'active': {'C1': ['robot1', 'robot2']}, 'run_id': 'run'}
    assert unpack_progress(progress) == progress
    with pytest.raises(LinkError, match='Invalid mission progress'):
        unpack_progress({**progress, 'active': {'C1': ['robot2', 'robot2']}})


def test_fleet_routes_goal_by_identity_and_only_returns_common_new_source_stamps():
    def peer(samples):
        goals = []
        return SimpleNamespace(samples=samples, dispatch=goals.append, goals=goals)

    first = peer({1.: 'first earlier', 2.: 'first common', 3.: 'first latest'})
    second = peer({2.: 'second common'})
    fleet = NetworkFleetAdapter({'robot1': first, 'robot2': second})
    assert fleet.select(0., 1.9) == 0.
    assert fleet.observe(1.9) == {}
    assert fleet.select(0., 2.5) == 2.
    assert fleet.observe(2.5) == {'robot1': 'first common', 'robot2': 'second common'}
    assert fleet.select(2., 3.) == 0.
    goal = NavigationGoal(1, 'robot2', 'map', Pose2D(1., 1.), 'C1')
    fleet.dispatch(goal)
    assert first.goals == [] and second.goals == [goal]


def test_headless_network_entry_point_imports_without_ros():
    source = """
import importlib.abc
import sys

def blocked(name):
    top = name.split('.')[0]
    return (top.startswith(('ament', 'rcl', 'ros', 'tf2', 'nav2', 'gazebo'))
            or top.endswith(('_msgs', '_srvs')) or top in {'launch', 'xacro'})

class BlockRos(importlib.abc.MetaPathFinder):
    def find_spec(self, fullname, path=None, target=None):
        if blocked(fullname):
            raise AssertionError(f'ROS import attempted: {fullname}')

assert not any(map(blocked, sys.modules))
sys.meta_path.insert(0, BlockRos())
sys.path.insert(0, sys.argv[1])
from edgeai_rescue.edge_client import NetworkRobotAdapter, main
assert not any(map(blocked, sys.modules))
"""
    package = Path(__file__).resolve().parents[1]
    result = subprocess.run([sys.executable, '-I', '-B', '-c', source, str(package)],
                            capture_output=True, text=True, timeout=30)
    assert result.returncode == 0, result.stderr
