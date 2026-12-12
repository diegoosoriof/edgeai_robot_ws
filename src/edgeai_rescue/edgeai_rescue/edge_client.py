"""Run the headless coordinator against a configured simulation fleet."""

import argparse
from contextlib import ExitStack
import json
import math
import os
from pathlib import Path
import socket
import time
import uuid

import yaml

from .configuration import load_mission_config
from .edge_coordinator import BackupGoal, EdgeCoordinator
from .edge_demo import load_reference_map
from .edge_fleet import LOOPBACK, read_profile, resolve_fleet
from .edge_wire import (DEFAULT_PORT, HANDSHAKE_SECONDS, LEASE_SECONDS, CommandConnection, LinkError, development_port,
                        fields, identifier, map_revision, real, unpack_observation)
from .geometry import Pose2D, polygon_at, polygons_overlap, target_slots
from .http_telemetry import TelemetryReceiver
from .instruction_interpreter import append_evidence, interpret_instruction
from .llm_client import LLMClient
from .mission_plan import target_catalog


class NetworkRobotAdapter:
    """Track one robot's socket, lease, observations and navigation results."""

    def __init__(self, link, record, telemetry=None):
        self.link, self.record = link, record
        self.telemetry = telemetry
        self.clock = 0.
        self.action = self.fault = None
        self.armed = self.closed = False
        self.stop_pending = False
        self.last_state_seq = 0
        self.observation_stamp = 0.
        self.samples = {}
        self.deadline = time.monotonic() + HANDSHAKE_SECONDS

    def poll(self):
        received = self.link.poll()
        updated = False
        for sequence, (kind, data) in enumerate(received, self.link.received - len(received) + 1):
            if kind == 'hello':
                fields(data, '')
                if self.telemetry is not None:
                    self.telemetry.register(self.link.robot, self.link.revision, self.link.session)
                self.link.send('hello')
                if self.stop_pending:
                    self.stop(self.link.robot)
                self.record('connected', robot=self.link.robot, session=self.link.session, map_revision=self.link.revision)
                continue
            if kind != 'state' or self.telemetry is not None:
                raise LinkError('Unexpected bridge message')
            self.accept_state(sequence, data)
            updated = True
        if self.telemetry is not None:
            for packet in self.telemetry.drain(self.link.robot):
                if time.monotonic() - packet['produced'] < LEASE_SECONDS:
                    self.accept_state(packet['seq'], packet['state'])
                    updated = True
        return updated

    def accept_state(self, sequence, data):
        fields(data, 'clock armed fault observation action')
        if (sequence <= self.last_state_seq or not real(data['clock']) or data['clock'] < self.clock
                or type(data['armed']) is not bool or not (data['fault'] is None or identifier(data['fault']))):
            raise LinkError('Invalid or regressed bridge state')
        observation = unpack_observation(data['observation'], data['action'])
        if observation is not None and (not 0. < observation.stamp <= data['clock']
                                        or observation.stamp < self.observation_stamp):
            raise LinkError('Invalid or regressed bridge observation stamp')
        if self.armed != data['armed']:
            self.record('authorization', robot=self.link.robot, time=data['clock'], armed=data['armed'])
        self.clock, self.armed, self.fault = data['clock'], data['armed'], data['fault']
        self.last_state_seq = sequence
        self.record('telemetry_rx', robot=self.link.robot, session=self.link.session, sequence=sequence,
                    time=self.clock, observation_age=self.clock - observation.stamp if observation else None)
        if data['action'] != self.action and data['action'] is not None:
            event = ('action_status' if self.action is None or any(
                self.action[key] != data['action'][key] for key in ('id', 'status', 'uuid')) else 'feedback')
            self.record(event, robot=self.link.robot, time=self.clock, **data['action'])
        self.action = data['action']
        if observation is None:
            self.samples.clear()
        else:
            self.observation_stamp = observation.stamp
            self.samples[observation.stamp] = observation
            if len(self.samples) > 16:
                del self.samples[next(iter(self.samples))]
            self.record('observation', robot=self.link.robot, time=self.clock, stamp=observation.stamp,
                        estimate=vars(observation.estimate.pose), localized=observation.localized,
                        available=observation.available,
                        velocity=vars(observation.velocity) if observation.velocity else None)

    def close(self):
        self.link.close()
        if self.telemetry is not None:
            self.telemetry.unregister(self.link.robot)

    def dispatch(self, goal):
        if isinstance(goal, BackupGoal):
            self.link.send('backup', seen=self.last_state_seq, id=goal.id, frame=goal.frame, distance=goal.distance)
        else:
            self.link.send('goal', seen=self.last_state_seq, id=goal.id, frame=goal.frame,
                           pose=[goal.pose.x, goal.pose.y, goal.pose.yaw], label=goal.label)
        self.record('dispatch', robot=self.link.robot, time=self.clock, id=goal.id, label=goal.label)

    def cancel(self, goal):
        if not self.closed:
            self.link.send('cancel', id=goal.id)
            self.record('cancel_requested', robot=self.link.robot, time=self.clock, id=goal.id)

    def stop(self, robot):
        if not self.closed:
            self.stop_pending = self.link.session is None
            if not self.stop_pending:
                self.link.send('stop', reason='Coordinator locked motion')

    def progress(self, mission, run_id):
        state = mission.state.name if mission else 'WAITING_FOR_PLAN'
        self.link.send('progress', seen=self.last_state_seq, clock=self.clock, state=state,
                       moving_robots=sorted(mission.moving_robots) if mission else [],
                       active=mission.active if mission else {}, run_id=run_id)


class NetworkFleetAdapter:
    """Route commands by robot and align shared-verifier samples by source stamp."""

    def __init__(self, peers):
        self.peers = peers
        self.snapshot = {}

    def select(self, after, now):
        common = set.intersection(*(set(peer.samples) for peer in self.peers.values()))
        stamp = max((value for value in common if after < value <= now), default=0.)
        self.snapshot = {robot: peer.samples[stamp] for robot, peer in self.peers.items()} if stamp else {}
        return stamp

    def observe(self, now):
        return self.snapshot

    def dispatch(self, goal):
        try:
            self.peers[goal.robot].dispatch(goal)
        except (OSError, LinkError) as error:
            self.disconnect(goal.robot, str(error))
            raise

    def cancel(self, goal):
        try:
            self.peers[goal.robot].cancel(goal)
        except (OSError, LinkError) as error:
            self.disconnect(goal.robot, str(error))

    def stop(self, robot):
        try:
            self.peers[robot].stop(robot)
        except (OSError, LinkError) as error:
            self.disconnect(robot, str(error))

    def disconnect(self, robot, reason):
        peer = self.peers[robot]
        if not peer.closed:
            peer.closed = True
            peer.close()
            peer.record('link_lost', robot=robot, time=peer.clock, reason=reason)


def run_coordinator(coordinator, fleet, record, clock_timeout):
    peers = fleet.peers
    mission = coordinator.mission
    run_id = uuid.uuid4().hex
    last_observation = 0.
    clock_sample = clock_advanced_at = None
    started = False
    terminal_at = last_state = None
    try:
        while True:
            try:
                wall = time.monotonic()
                if terminal_at is not None and wall - terminal_at >= LEASE_SECONDS:
                    break
                updates = []
                for robot, peer in peers.items():
                    if peer.closed:
                        continue
                    try:
                        if wall >= peer.deadline:
                            raise LinkError('Bridge observation stream timed out')
                        if peer.poll():
                            peer.deadline = wall + LEASE_SECONDS
                            updates.append(peer)
                            if peer.fault is not None:
                                coordinator.stop(peer.fault)
                    except (OSError, LinkError) as error:
                        fleet.disconnect(robot, str(error))
                        coordinator.stop(f'{robot}: {error}')
                now = min(peer.clock for peer in peers.values())
                if not mission.terminal:
                    if all(peer.armed for peer in peers.values()):
                        started = True
                    elif started:
                        coordinator.stop('Fleet motion authorization was withdrawn')
                if started and not mission.terminal:
                    if clock_sample is None or now > clock_sample:
                        clock_sample, clock_advanced_at = now, wall
                    elif wall - clock_advanced_at >= clock_timeout:
                        coordinator.stop('Bridge simulation clock stopped advancing')
                if started and not mission.terminal and now > (coordinator.last_tick or 0.):
                    stamp = fleet.select(last_observation, now)
                    if stamp or now - last_observation > coordinator.localization['max_observation_gap']:
                        try:
                            coordinator.tick(now)
                        except (OSError, LinkError) as error:
                            coordinator.stop(f'Goal dispatch failed: {error}')
                        last_observation = stamp or last_observation
                        if coordinator.verifier.stationarity is not None and coordinator.verification is not None:
                            record('verification', **coordinator.verification)
                for peer in updates:
                    if not peer.closed:
                        try:
                            peer.progress(mission if started or mission.terminal else None, run_id)
                        except (OSError, LinkError) as error:
                            fleet.disconnect(peer.link.robot, str(error))
                            coordinator.stop(f'{peer.link.robot}: {error}')
                time.sleep(.02)
            except KeyboardInterrupt:
                coordinator.stop('Stopped by operator on Edge')

            state = mission.state.name if started or mission.terminal else 'WAITING_FOR_PLAN'
            if state != last_state:
                record('mission_state', time=min(peer.clock for peer in peers.values()),
                       state=state, reason=mission.reason if state != 'WAITING_FOR_PLAN' else None)
                last_state = state
            if terminal_at is None and mission.terminal:
                terminal_at = time.monotonic()
    finally:
        for peer in peers.values():
            peer.close()
    return mission.summary()


def endpoint(value):
    try:
        robot, address = value.split('=', 1)
        host, port = address.rsplit(':', 1)
        socket.inet_pton(socket.AF_INET, host)
        return robot, (host, development_port(port))
    except (OSError, ValueError) as error:
        raise argparse.ArgumentTypeError('Expected ROBOT=IPv4:PORT on an unreserved port') from error


def configure_staging(config, overrides, grid, footprint):
    """Use optional development staging poses without modifying the arena or rescue slots."""
    for name, poses in overrides.items():
        target = config['targets'].get(name)
        if target is None or not isinstance(poses, list) or len(poses) != len(target_slots(target)):
            raise ValueError(f'Provide one staging pose per configured {name} rescue slot')
        placed = []
        center_x, center_y = target['center']
        for values in poses:
            if not isinstance(values, list) or len(values) != 3 or not all(map(real, values)):
                raise ValueError(f'Invalid {name} staging pose')
            pose = Pose2D(*values)
            polygon = polygon_at(pose, footprint, padding=.03)
            if (math.hypot(pose.x - center_x, pose.y - center_y) <= target['radius']
                    or not grid.pose_is_free(pose, footprint, padding=.03)
                    or any(polygons_overlap(polygon, prior, clearance=.08) for prior in placed)):
                raise ValueError(f'{name} staging pose needs map and peer clearance outside the rescue radius')
            placed.append(polygon)
        target['staging'] = poses


def load_footprint(path):
    points = yaml.safe_load(path.read_text())
    if (not isinstance(points, list) or len(points) < 3 or any(
            not isinstance(point, list) or len(point) != 2 or not all(map(real, point)) for point in points)):
        raise ValueError('Footprint must contain at least three finite x/y pairs')
    orientation = None
    for index, (x, y) in enumerate(points):
        ax, ay = points[(index + 1) % len(points)]
        for offset in range(2, len(points)):
            px, py = points[(index + offset) % len(points)]
            side = (ax - x)*(py - y) - (ay - y)*(px - x)
            if side == 0. or (orientation is not None and (side > 0.) != orientation):
                raise ValueError('Footprint must be a nondegenerate convex polygon in vertex order')
            orientation = side > 0.
    return points


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map-yaml', type=Path, required=True)
    parser.add_argument('--mission-config', type=Path, required=True)
    parser.add_argument('--arena-share', type=Path, required=True)
    parser.add_argument('--footprint-file', type=Path, required=True)
    parser.add_argument('--fleet', type=Path, help='versioned simulation fleet profile')
    parser.add_argument('--robot')
    parser.add_argument('--host')
    parser.add_argument('--port', type=development_port)
    parser.add_argument('--endpoint', type=endpoint, action='append', metavar='ROBOT=IPv4:PORT')
    parser.add_argument('--plan', type=Path, help='structured mission YAML and optional execution settings')
    parser.add_argument('--instruction', help='one initial English rescue instruction; mutually exclusive with --plan')
    parser.add_argument('--execution-options', type=Path,
                        help='YAML containing only stationarity, staging, and/or depart_after_rescue settings')
    parser.add_argument('--api-base', default='http://127.0.0.1:8000/v1',
                        help='loopback OpenAI-compatible inference API')
    parser.add_argument('--model', default='', help='explicit model name; empty discovers the first model')
    parser.add_argument('--inference-timeout', type=float, default=30., help='per-request timeout in seconds')
    parser.add_argument('--overall-timeout', type=float, default=90., help='total inference deadline in seconds')
    parser.add_argument('--max-attempts', type=int, default=3, help='bounded completion attempts (1-5)')
    parser.add_argument('--max-tokens', type=int, default=1024)
    parser.add_argument('--temperature', type=float, default=0.)
    parser.add_argument('--max-response-bytes', type=int, default=1000000)
    parser.add_argument('--json-mode', action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument('--evidence-dir', type=Path, default=Path('runs/edge_client'))
    args = parser.parse_args(argv)
    if args.instruction and args.plan:
        parser.error('Use either --instruction or --plan, not both')
    if args.execution_options and not args.instruction:
        parser.error('--execution-options is only used with --instruction')
    if sum((bool(args.fleet), bool(args.endpoint), any(v is not None for v in (args.robot, args.host, args.port)))) > 1:
        parser.error('Choose --fleet, --endpoint, or the single-robot options')
    if args.fleet and not (args.plan or args.instruction):
        parser.error('--fleet requires an explicit --plan or --instruction')
    try:
        config = load_mission_config(args.mission_config, args.arena_share)
        telemetry_endpoint = None
        if args.fleet:
            profile = read_profile(args.fleet)
            config['robots'], endpoints = resolve_fleet(config, profile.entries)
            telemetry_endpoint = profile.telemetry_endpoint
        else:
            selected = args.endpoint or [(args.robot or 'robot2', (args.host or LOOPBACK, args.port or DEFAULT_PORT))]
            for _, (host, _) in selected:
                socket.inet_pton(socket.AF_INET, host)
            config['robots'], endpoints = resolve_fleet(
                config, [(robot, address, True, None) for robot, address in selected])
    except (OSError, ValueError, yaml.YAMLError) as error:
        parser.error(str(error))
    execution_options = {}
    if args.instruction:
        if args.execution_options:
            execution_options = yaml.safe_load(args.execution_options.read_text())
            if not isinstance(execution_options, dict) or set(execution_options)-{
                    'stationarity', 'staging', 'depart_after_rescue'}:
                parser.error('Execution options may contain only stationarity, staging, and depart_after_rescue')
        args.evidence_dir.mkdir(parents=True, exist_ok=True)
        try:
            client = LLMClient(args.api_base, os.environ.get('LLM_API_KEY', ''), args.inference_timeout,
                               args.max_response_bytes)
        except ValueError as error:
            append_evidence(args.evidence_dir/'instruction_interpretations.jsonl', {
                'request_id': uuid.uuid4().hex, 'instruction': args.instruction,
                'outcome': 'rejected', 'category': 'invalid_configuration', 'reason': str(error),
            })
            parser.exit(2, f'Invalid inference configuration: {error}\n')
        result = interpret_instruction(
            args.instruction, target_catalog(config), list(endpoints), client, model=args.model,
            overall_timeout=args.overall_timeout, max_attempts=args.max_attempts,
            max_tokens=args.max_tokens, temperature=args.temperature, json_mode=args.json_mode)
        append_evidence(args.evidence_dir/'instruction_interpretations.jsonl', result['evidence'])
        print(json.dumps({'request_id': result['request_id'], 'outcome': result['outcome'],
                          'category': result['category'], 'reason': result['reason'],
                          'model': result['model'], 'retry_count': result['retry_count']},
                         separators=(',', ':')), flush=True)
        if result['outcome'] != 'accepted':
            parser.exit(2, f'Instruction was not accepted ({result["category"]}): {result["reason"]}\n')
        plan = {'tasks': result['plan']['tasks'], **execution_options}
    else:
        plan = yaml.safe_load(args.plan.read_text()) if args.plan else {'tasks': [{'id': 'normal', 'target': 'S1'}]}
    if (not isinstance(plan, dict) or not isinstance(plan.get('staging', {}), dict)
            or type(plan.get('depart_after_rescue', False)) is not bool):
        parser.error('Plan must be a mapping with optional staging and Boolean depart_after_rescue')
    if (args.fleet or len(endpoints) > 1) and not plan.get('stationarity'):
        parser.error('Fleet profiles and multi-robot runs require measured stationarity limits')
    try:
        grid = load_reference_map(args.map_yaml)
        footprint = load_footprint(args.footprint_file)
        configure_staging(config, plan.get('staging', {}), grid, footprint)
        fleet = NetworkFleetAdapter({})
        coordinator = EdgeCoordinator(config, grid, footprint, fleet, stationarity=plan.get('stationarity'),
                                      depart_after_rescue=plan.get('depart_after_rescue', False))
        coordinator.submit_plan(plan, defer_fleet_size=not args.instruction)
        revision = map_revision(grid, config['map_frame'])
        clock_timeout = (config.get('executor') or {}).get('clock_stall_timeout', 5.)
        if not real(clock_timeout) or clock_timeout <= 0.:
            raise ValueError('clock_stall_timeout must be finite and positive')
    except (OSError, ValueError, yaml.YAMLError) as error:
        parser.error(str(error))
    args.evidence_dir.mkdir(parents=True, exist_ok=True)
    evidence = args.evidence_dir / f'edge_{uuid.uuid4().hex}.jsonl'
    with evidence.open('x', buffering=1) as stream, ExitStack() as stack:
        def record(event, **data):
            entry = json.dumps({'event': event, 'monotonic': time.monotonic(), **data},
                               allow_nan=False, separators=(',', ':'))
            stream.write(entry + '\n')
            if event not in ('observation', 'feedback', 'verification', 'telemetry_rx'):
                print(entry, flush=True)

        try:
            telemetry = TelemetryReceiver(telemetry_endpoint) if telemetry_endpoint is not None else None
            if telemetry is not None:
                stack.callback(telemetry.close)
            deadline = time.monotonic() + HANDSHAKE_SECONDS
            for robot, address in endpoints.items():
                remaining = deadline - time.monotonic()
                if remaining <= 0.:
                    raise TimeoutError('Fleet connection deadline expired')
                sock = stack.enter_context(socket.create_connection(address, timeout=remaining))
                link = CommandConnection(sock, robot, revision)
                stack.callback(link.join)
                stack.callback(link.close)
                fleet.peers[robot] = NetworkRobotAdapter(link, record, telemetry)
        except OSError as error:
            parser.exit(1, f'Cannot connect to the bridge: {error}\n')
        summary = run_coordinator(coordinator, fleet, record, clock_timeout)
        record('summary', **summary)
    return 0 if summary['state'] == 'COMPLETED' and all(
        task['state'] == 'COMPLETED' for task in summary['tasks'].values()) else 1


if __name__ == '__main__':
    raise SystemExit(main())
