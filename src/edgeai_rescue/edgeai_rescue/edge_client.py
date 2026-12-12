"""Run the headless coordinator against one or two local ROS bridges."""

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
from .edge_wire import (DEFAULT_PORT, HANDSHAKE_SECONDS, LEASE_SECONDS, Link, LinkError, development_port,
                        fields, identifier, map_revision, real, unpack_observation)
from .geometry import Pose2D, polygon_at, polygons_overlap, target_slots
from .instruction_interpreter import append_evidence, interpret_instruction
from .llm_client import LLMClient
from .mission_plan import target_catalog


class NetworkRobotAdapter:
    """Track one robot's socket, lease, observations and navigation results."""

    def __init__(self, link, record):
        self.link, self.record = link, record
        self.clock = 0.
        self.action = self.fault = None
        self.armed = self.closed = False
        self.last_state_seq = 0
        self.samples = {}
        self.deadline = time.monotonic() + HANDSHAKE_SECONDS

    def poll(self):
        received = self.link.poll()
        for kind, data in received:
            if kind == 'hello':
                fields(data, '')
                self.link.send('hello')
                self.record('connected', robot=self.link.robot, session=self.link.session, map_revision=self.link.revision)
                continue
            if kind != 'state':
                raise LinkError('Unexpected bridge message')
            fields(data, 'clock armed fault observation action')
            if (not real(data['clock']) or data['clock'] < self.clock or type(data['armed']) is not bool
                    or not (data['fault'] is None or identifier(data['fault']))):
                raise LinkError('Invalid or regressed bridge state')
            observation = unpack_observation(data['observation'], data['action'])
            self.clock, self.armed, self.fault = data['clock'], data['armed'], data['fault']
            if data['action'] != self.action and data['action'] is not None:
                event = ('action_status' if self.action is None or any(
                    self.action[key] != data['action'][key] for key in ('id', 'status', 'uuid')) else 'feedback')
                self.record(event, robot=self.link.robot, time=self.clock, **data['action'])
            self.action = data['action']
            if observation is not None:
                self.samples[observation.stamp] = observation
                if len(self.samples) > 16:
                    del self.samples[next(iter(self.samples))]
                self.record('observation', robot=self.link.robot, time=self.clock, stamp=observation.stamp,
                            estimate=vars(observation.estimate.pose), localized=observation.localized,
                            velocity=vars(observation.velocity) if observation.velocity else None)
        if received and received[-1][0] == 'state':
            self.last_state_seq = self.link.received
            return True
        return False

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
            self.link.send('stop', reason='Coordinator locked motion')

    def progress(self, mission, run_id):
        state = mission.state.name if mission else 'WAITING_FOR_PLAN'
        self.link.send('progress', seen=self.last_state_seq, clock=self.clock, state=state,
                       moving=bool(mission and self.link.robot in mission.moving_robots),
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
        self.peers[goal.robot].dispatch(goal)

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
            peer.link.close()
            peer.record('link_lost', robot=robot, time=peer.clock, reason=reason)


def run_coordinator(config, grid, footprint, sockets, record, plan):
    revision = map_revision(grid, config['map_frame'])
    peers = {robot: NetworkRobotAdapter(Link(sock, robot, revision), record) for robot, sock in sockets.items()}
    fleet = NetworkFleetAdapter(peers)
    coordinator = EdgeCoordinator(config, grid, footprint, fleet, stationarity=plan.get('stationarity'),
                                  depart_after_rescue=plan.get('depart_after_rescue', False))
    run_id = uuid.uuid4().hex
    last_observation = 0.
    terminal_at = last_state = None
    reason = None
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
                                reason = peer.fault
                                coordinator.stop(reason)
                    except (OSError, LinkError) as error:
                        reason = f'{robot}: {error}'
                        fleet.disconnect(robot, str(error))
                        coordinator.stop(reason)
                now = min(peer.clock for peer in peers.values())
                if coordinator.mission is None and not coordinator.stopped and all(peer.armed for peer in peers.values()):
                    coordinator.submit_plan(plan)
                mission = coordinator.mission
                if mission and not mission.terminal and now > (coordinator.last_tick or 0.):
                    stamp = fleet.select(last_observation, now)
                    if stamp or now - last_observation > coordinator.localization['max_observation_gap']:
                        coordinator.tick(now)
                        last_observation = stamp or last_observation
                        if plan.get('stationarity') and coordinator.verification is not None:
                            record('verification', **coordinator.verification)
                for peer in updates:
                    if not peer.closed:
                        peer.progress(mission, run_id)
                time.sleep(.02)
            except KeyboardInterrupt:
                reason = 'Stopped by operator on Edge'
                coordinator.stop(reason)

            mission = coordinator.mission
            state = mission.state.name if mission else 'WAITING_FOR_PLAN'
            if state != last_state:
                record('mission_state', time=min(peer.clock for peer in peers.values()),
                       state=state, reason=mission.reason if mission else None)
                last_state = state
            if terminal_at is None and (coordinator.stopped or (mission and mission.terminal)):
                terminal_at = time.monotonic()
    except (OSError, LinkError) as error:
        reason = str(error)
        coordinator.stop(reason)
    finally:
        for peer in peers.values():
            peer.link.close()
    if coordinator.mission is not None:
        return coordinator.mission.summary()
    return {'state': 'STOPPED', 'reason': reason, 'tasks': {}}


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


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map-yaml', type=Path, required=True)
    parser.add_argument('--mission-config', type=Path, required=True)
    parser.add_argument('--arena-share', type=Path, required=True)
    parser.add_argument('--footprint-file', type=Path, required=True)
    parser.add_argument('--robot', default='robot2')
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=development_port, default=DEFAULT_PORT)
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
    config = load_mission_config(args.mission_config, args.arena_share)
    endpoints = dict(args.endpoint or [(args.robot, (args.host, args.port))])
    if (args.endpoint and len(args.endpoint) != len(endpoints) or not 1 <= len(endpoints) <= 2
            or len(set(endpoints.values())) != len(endpoints) or not endpoints.keys() <= config['robots'].keys()):
        parser.error('Choose one or two configured robots with unique identities and endpoints')
    config['robots'] = {robot: config['robots'][robot] for robot in endpoints}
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
    if len(endpoints) > 1 and not plan.get('stationarity'):
        parser.error('A two-robot plan must include measured stationarity limits')
    grid = load_reference_map(args.map_yaml)
    footprint = yaml.safe_load(args.footprint_file.read_text())
    try:
        configure_staging(config, plan.get('staging', {}), grid, footprint)
    except ValueError as error:
        parser.error(str(error))
    args.evidence_dir.mkdir(parents=True, exist_ok=True)
    evidence = args.evidence_dir / f'edge_{uuid.uuid4().hex}.jsonl'
    with evidence.open('x', buffering=1) as stream, ExitStack() as stack:
        def record(event, **data):
            entry = json.dumps({'event': event, **data}, allow_nan=False, separators=(',', ':'))
            stream.write(entry + '\n')
            if event not in ('observation', 'feedback', 'verification'):
                print(entry, flush=True)

        try:
            sockets = {}
            for robot, address in endpoints.items():
                socket.inet_pton(socket.AF_INET, address[0])
                sockets[robot] = stack.enter_context(socket.create_connection(address, timeout=HANDSHAKE_SECONDS))
        except OSError as error:
            parser.exit(1, f'Cannot connect to the bridge: {error}\n')
        summary = run_coordinator(config, grid, footprint, sockets, record, plan)
        record('summary', **summary)
    return 0 if summary['state'] == 'COMPLETED' and all(
        task['state'] == 'COMPLETED' for task in summary['tasks'].values()) else 1


if __name__ == '__main__':
    raise SystemExit(main())
