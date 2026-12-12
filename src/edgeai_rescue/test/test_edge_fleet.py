"""Exercise the CLI against independent TCP peers without a ROS graph."""

from contextlib import ExitStack, contextmanager
import json
import socket
from threading import Event, Thread
import time

import pytest
import yaml

from edgeai_rescue.edge_client import main
from edgeai_rescue.edge_demo import load_reference_map
from edgeai_rescue.edge_fleet import LOOPBACK, load_profile
from edgeai_rescue.edge_wire import Link, LinkError, ORGANIZER_PORTS, WIRE_VERSION, map_revision
from edgeai_rescue.http_telemetry import HttpPublisher, STATE_PATH


IDS = ('atlas', 'Rhea', 'field_3', 'field_4')
CENTERS = ((1., 1.), (4., 1.), (1., 4.), (4., 4.))


def dump(path, values):
    path.write_text(yaml.safe_dump(values, sort_keys=False))
    return str(path)


@pytest.fixture
def inputs(tmp_path):
    config_dir = tmp_path/'config'
    config_dir.mkdir()
    starts = {robot: {'x': x-.3, 'y': y-.7, 'yaw': 0.} for robot, (x, y) in zip(IDS, CENTERS)}
    targets = {f'rescue{i}': {'id': i+1, 'type': 'single_rescue', 'center': [x, y],
                              'radius': .5, 'hold_seconds': 10.}
               for i, (x, y) in enumerate(CENTERS)}
    targets['pair'] = {'id': 5, 'type': 'cooperative_rescue', 'center': [2.5, 2.5],
                       'radius': .7, 'hold_seconds': 10.}
    dump(config_dir/'rescue_robots.yaml', {k: starts[k] for k in IDS[:2]})
    dump(config_dir/'rescue_targets.yaml', {'targets': targets})
    mission = dump(tmp_path/'mission.yaml', {
        'map_frame': 'map', 'additional_robots': {k: starts[k] for k in IDS[2:]},
        'targets': {**{f'rescue{i}': {'slots': [[x-.3, y, 0.]]} for i, (x, y) in enumerate(CENTERS)},
                    'pair': {'slots': [[2.15, 2.8, 0.], [2.85, 2.8, 0.]]}},
        'localization': {'ready_samples': 2, 'max_observation_gap': .5, 'max_tf_age': .5,
                         'max_pose_age': .5, 'max_scan_age': .5, 'max_xy_variance': .02, 'max_yaw_variance': .1},
    })
    (tmp_path/'map.pgm').write_bytes(b'P5\n24 24\n255\n' + b'\xfe' * (24 * 24))
    map_path = tmp_path/'map.yaml'
    dump(map_path, {'image': 'map.pgm', 'mode': 'trinary', 'negate': 0, 'resolution': .25,
                    'origin': [0., 0., 0.], 'occupied_thresh': .65, 'free_thresh': .196})
    footprint = dump(tmp_path/'footprint.yaml', [[-.23, -.17], [.2, -.17], [.2, .17], [-.23, .17]])
    args = ['--map-yaml', str(map_path), '--mission-config', mission, '--arena-share', str(tmp_path),
            '--footprint-file', footprint, '--evidence-dir', str(tmp_path/'evidence')]
    return args, starts, map_revision(load_reference_map(map_path), 'map')


def fleet_profile(path, robots, addresses, telemetry=None):
    profile = {'version': 1, 'transport': 'simulation_tcp',
               'robots': [{'id': robot, 'control_endpoint': f'{host}:{port}', 'ros_domain_id': 86 + i}
                          for i, (robot, (host, port)) in enumerate(zip(robots, addresses))]}
    if telemetry is not None:
        profile.update(transport='simulation_http_tcp', telemetry_endpoint=f'{telemetry[0]}:{telemetry[1]}')
    return dump(path, profile)


def development_socket(stack):
    while True:
        listener = stack.enter_context(socket.socket())
        listener.bind((LOOPBACK, 0))
        if listener.getsockname()[1] not in ORGANIZER_PORTS:
            return listener
        listener.close()


@contextmanager
def bridges(robots, starts, revision, fault=None, split=False):
    """Provide one session per robot and a shared synthetic verification clock."""
    stopped = Event()
    trace = []
    errors = []
    with ExitStack() as stack:
        telemetry = None
        listeners = []
        for _ in robots:
            listener = development_socket(stack)
            listener.listen()
            listener.settimeout(3.)
            listeners.append(listener)
        if split:
            reserved = development_socket(stack)
            telemetry = reserved.getsockname()
            reserved.close()

        def serve():
            try:
                with ExitStack() as connections:
                    peers, publishers = {}, {}
                    for robot, listener in zip(robots, listeners):
                        sock, _ = listener.accept()
                        connections.enter_context(sock)
                        name = 'unexpected_robot' if robot == robots[-1] and fault == 'identity' else robot
                        link = Link(sock, name, revision, f'session-{robot}')
                        link.send('hello')
                        peers[robot] = link
                        if telemetry is not None:
                            publisher = HttpPublisher(telemetry, STATE_PATH)
                            publishers[robot] = publisher
                            connections.callback(publisher.close)
                    trace.append(('connected_sessions', tuple(peers)))
                    active, positions, reported_at = {}, {}, {}
                    activated = set()
                    for robot in robots:
                        positions[robot] = [starts[robot][key] for key in ('x', 'y', 'yaw')]
                    fault_at = None
                    deadline = time.monotonic() + 8.
                    tick = 0
                    while peers and not stopped.is_set() and time.monotonic() < deadline:
                        tick += 1
                        clock = (fault_at or tick)/25. if fault == 'clock' else tick/25.
                        if fault_at is None and (len(activated) == len(robots)
                                                 or (fault == 'malformed' and tick == 6)):
                            fault_at = tick
                        for robot, link in tuple(peers.items()):
                            try:
                                for kind, body in link.poll():
                                    if kind in ('goal', 'cancel', 'stop'):
                                        trace.append((kind, robot, body, tick))
                                    if kind == 'goal':
                                        active[robot] = (body, tick)
                                    elif kind == 'cancel':
                                        active.pop(robot, None)
                                    elif kind == 'stop':
                                        active.pop(robot, None)
                                if not link.received:
                                    continue
                                target_fault = fault_at is not None and robot == robots[-1]
                                if target_fault and fault in ('disconnect', 'malformed'):
                                    if fault == 'malformed':
                                        link.socket.sendall(b'{invalid\n')
                                    else:
                                        link.close()
                                        peers.pop(robot)
                                    continue
                                action = None
                                if robot in active:
                                    body, started = active[robot]
                                    is_active = fault is not None or tick < started + 5
                                    if is_active:
                                        activated.add(robot)
                                    else:
                                        positions[robot] = body['pose']
                                    action = {'id': body['id'], 'uuid': f'{robot}-{body["id"]}',
                                              'status': 'ACTIVE' if is_active else 'SUCCEEDED',
                                              'distance_remaining': .1 if is_active else 0., 'traffic_waiting': False}
                                stamp = clock
                                if target_fault and fault == 'stale':
                                    stamp = reported_at[robot]
                                elif target_fault and fault == 'future':
                                    stamp = clock + 1.
                                reported_at[robot] = stamp
                                observation = {
                                    'stamp': stamp, 'frame': 'map', 'available': True, 'localized': True,
                                    'pose': positions[robot], 'tf_stamp': stamp, 'pose_stamp': stamp,
                                    'scan_stamp': stamp, 'xy_variance': .001, 'yaw_variance': .001,
                                    'velocity': {'stamp': stamp, 'linear_speed': 0., 'angular_speed': 0.},
                                }
                                if target_fault and fault == 'missing':
                                    observation = None
                                armed = tick >= (9 if robot == robots[-1] else 4)
                                state = {'clock': clock, 'armed': armed, 'fault': None,
                                         'observation': observation, 'action': action}
                                if telemetry is None:
                                    link.send('state', **state)
                                elif not (target_fault and fault == 'http_loss'):
                                    publishers[robot].publish({
                                        'version': WIRE_VERSION, 'robot': robot, 'map': revision,
                                        'session': link.session, 'produced': time.monotonic(), 'state': state,
                                        'seq': fault_at - 1 if target_fault and fault == 'replay' else tick,
                                    })
                            except (LinkError, OSError):
                                peers.pop(robot)
                        time.sleep(.01)
            except Exception as error:
                errors.append(error)

        thread = Thread(target=serve, daemon=True)
        thread.start()
        try:
            yield [listener.getsockname() for listener in listeners], trace, telemetry
        finally:
            stopped.set()
            thread.join(timeout=4.)
            assert not thread.is_alive()
            assert not errors, errors


def execute(tmp_path, inputs, robots, *, fault=None, targets=None, split=False):
    args, starts, revision = inputs
    tasks = [{'target': target} for target in (targets or [f'rescue{i}' for i, _ in enumerate(robots)])]
    plan = dump(tmp_path/'plan.yaml', {'tasks': tasks, 'stationarity': {
        'max_age': .25, 'max_linear_speed': .01, 'max_angular_speed': .02}})
    with bridges(robots, starts, revision, fault, split) as (addresses, trace, telemetry):
        profile = fleet_profile(tmp_path/'fleet.yaml', robots, addresses, telemetry)
        status = main([*args, '--fleet', profile, '--plan', plan])
    log = next((tmp_path/'evidence').glob('*.jsonl'))
    records = [json.loads(line) for line in log.read_text().splitlines()]
    summary, = [item for item in records if item['event'] == 'summary']
    return status, summary, records, trace


@pytest.mark.parametrize('count', [1, 2, 3, 4])
@pytest.mark.parametrize('split', [False, True], ids=['tcp', 'split'])
def test_fleet_connects_routes_and_completes(count, split, tmp_path, inputs):
    robots = IDS[:count]
    status, summary, records, trace = execute(tmp_path, inputs, robots, split=split)
    assert status == 0 and summary['state'] == 'COMPLETED'
    assert {row['robot'] for row in records if row['event'] == 'connected'} == set(robots)
    assert len({row['session'] for row in records if row['event'] == 'connected'}) == count
    goals = [(robot, body['label']) for kind, robot, body, *rest in trace[1:] if kind == 'goal']
    assert sorted(goals) == sorted((robot, f'task{i+1}:slot0') for i, robot in enumerate(robots))
    assert all(tick >= 9 for kind, _, _, tick in trace[1:] if kind == 'goal')
    assert {row['robot'] for row in records if row['event'] == 'action_status' and row['status'] == 'SUCCEEDED'} == set(robots)
    verified = [target for row in records if row['event'] == 'verification'
                for target in row['targets'].values() if target['completed']]
    assert verified and all(target['held_seconds'] >= 10. for target in verified)


def test_one_robot_completes_independent_rescue_and_records_infeasible_pair(tmp_path, inputs):
    status, summary, _, trace = execute(tmp_path, inputs, IDS[:1], targets=['rescue0', 'pair'])
    assert status == 1 and summary['state'] == 'FAILED'
    assert summary['tasks']['task1']['state'] == 'COMPLETED'
    assert summary['tasks']['task2']['state'] == 'INFEASIBLE'
    assert [event[2]['label'] for event in trace if event[0] == 'goal'] == ['task1:slot0']


@pytest.mark.parametrize('split', [False, True], ids=['tcp', 'split'])
def test_two_peers_complete_a_simultaneous_stationary_hold(split, tmp_path, inputs):
    status, summary, records, _ = execute(tmp_path, inputs, IDS[:2], targets=['pair'], split=split)
    assert status == 0
    assert summary['tasks']['task1']['participants'] == sorted(IDS[:2])
    assert any(row['event'] == 'verification' and row['targets']['pair']['held_seconds'] >= 10.
               and all(row['stationary'][robot] for robot in IDS[:2]) for row in records)


@pytest.mark.parametrize('fault, reason', [
    ('identity', 'identity'), ('malformed', 'JSON'), ('disconnect', 'field_4:'),
    ('stale', 'stale'), ('missing', 'stale'), ('future', 'stamp'), ('clock', 'clock stopped'),
])
def test_fleet_stops_on_bad_link_or_observations(fault, reason, tmp_path, inputs):
    if fault == 'clock':
        mission_path = tmp_path/'mission.yaml'
        mission = yaml.safe_load(mission_path.read_text())
        mission['executor'] = {'clock_stall_timeout': .2}
        dump(mission_path, mission)
    status, summary, records, trace = execute(tmp_path, inputs, IDS, fault=fault)
    assert status == 1 and summary['state'] == 'STOPPED'
    assert reason in summary['reason']
    if fault == 'disconnect':
        assert any(row['event'] == 'link_lost' and row['robot'] == 'field_4' for row in records)
    assert {item['state'] for item in summary['tasks'].values()} == {'INTERRUPTED'}
    assert {row[1] for row in trace if row[0] == 'stop'} >= set(IDS[:-1])
    if fault in ('identity', 'malformed'):
        assert not any(row['event'] == 'dispatch' for row in records)
    else:
        assert {row[1] for row in trace if row[0] == 'cancel'} >= set(IDS[:-1])


@pytest.mark.parametrize('fault, reason', [
    ('http_loss', 'stream timed out'), ('replay', 'stream timed out'),
    ('disconnect', 'field_4:'), ('stale', 'stale'), ('future', 'stamp'),
])
def test_split_fleet_stops_when_either_channel_fails(fault, reason, tmp_path, inputs):
    status, summary, records, trace = execute(tmp_path, inputs, IDS, fault=fault, split=True)
    assert status == 1 and summary['state'] == 'STOPPED'
    assert reason in summary['reason']
    assert {row[1] for row in trace if row[0] == 'goal'} == set(IDS)
    assert {row[1] for row in trace if row[0] == 'cancel'} >= set(IDS[:-1])
    assert {row[1] for row in trace if row[0] == 'stop'} >= set(IDS[:-1])
    if fault in ('http_loss', 'replay'):
        assert any(row['event'] == 'link_lost' and row['robot'] == 'field_4'
                   and row['reason'] == 'Bridge observation stream timed out' for row in records)


@pytest.mark.parametrize('change', ['duplicate_id', 'duplicate_port', 'duplicate_domain', 'reserved_port',
                                    'unknown_robot', 'invalid_domain', 'mixed_domains', 'nonlocal', 'all_disabled'])
def test_profile_validation_rejects_bad_entries(change, tmp_path):
    original = [{'id': 'atlas', 'control_endpoint': '127.0.0.1:18868', 'ros_domain_id': 86},
                {'id': 'Rhea', 'control_endpoint': '127.0.0.1:18869', 'ros_domain_id': 87}]
    if change == 'duplicate_id':
        original[1]['id'] = 'atlas'
    elif change == 'duplicate_port':
        original[1]['control_endpoint'] = original[0]['control_endpoint']
    elif change == 'duplicate_domain':
        original[1]['ros_domain_id'] = original[0]['ros_domain_id']
    elif change == 'reserved_port':
        original[1]['control_endpoint'] = '127.0.0.1:8767'
    elif change == 'unknown_robot':
        original[1]['id'] = 'other_robot'
    elif change == 'invalid_domain':
        original[1]['ros_domain_id'] = True
    elif change == 'mixed_domains':
        original[1].pop('ros_domain_id')
    elif change == 'nonlocal':
        original[1]['control_endpoint'] = '192.0.2.1:18869'
    else:
        for robot in original:
            robot['enabled'] = False
    path = tmp_path/'fleet.yaml'
    dump(path, {'version': 1, 'transport': 'simulation_tcp', 'robots': original})
    with pytest.raises(ValueError):
        load_profile(path, {'robots': {robot: {'x': 0., 'y': 0., 'yaw': 0.} for robot in IDS}})


def test_profile_can_select_a_noncontiguous_subset(tmp_path):
    path = tmp_path/'fleet.yaml'
    dump(path, {'version': 1, 'transport': 'simulation_tcp', 'robots': [
        {'id': robot, 'control_endpoint': f'127.0.0.1:{18868+i}', 'enabled': i in (0, 3)}
        for i, robot in enumerate(IDS)]})
    starts = {robot: {'x': i, 'y': 0., 'yaw': 0.} for i, robot in enumerate(IDS)}
    robots, endpoints = load_profile(path, {'robots': {robot: starts[robot] for robot in IDS[:2]},
                                           'additional_robots': {robot: starts[robot] for robot in IDS[2:]}})
    assert tuple(robots) == tuple(endpoints) == (IDS[0], IDS[3])
    assert robots[IDS[3]] == starts[IDS[3]]


@pytest.mark.parametrize('failure', ['mixed', 'invalid_plan', 'missing_stationarity', 'invalid_footprint'])
def test_cli_rejects_bad_inputs_before_opening_sockets(failure, tmp_path, inputs, monkeypatch):
    args, _, _ = inputs
    profile = fleet_profile(tmp_path/'fleet.yaml', IDS[:1], [(LOOPBACK, 18868)])
    selected = ['--fleet', profile]
    plan = {'tasks': [{'target': 'unknown' if failure == 'invalid_plan' else 'rescue0'}]}
    if failure != 'missing_stationarity':
        plan['stationarity'] = {'max_age': .25, 'max_linear_speed': .01, 'max_angular_speed': .02}
    if failure == 'mixed':
        selected += ['--host', LOOPBACK]
    if failure == 'invalid_footprint':
        dump(tmp_path/'footprint.yaml', [[0., 1.], [.59, -.81], [-.95, .31], [.95, .31], [-.59, -.81]])

    def forbidden(*args, **kwargs):
        pytest.fail('A socket was opened for invalid input')

    monkeypatch.setattr(socket, 'create_connection', forbidden)
    with pytest.raises(SystemExit) as result:
        main([*args, *selected, '--plan', dump(tmp_path/'plan.yaml', plan)])
    assert result.value.code == 2
