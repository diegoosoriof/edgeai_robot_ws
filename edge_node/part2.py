"""Run one operator-started rescue session on Edge. All four agents connect over SSH."""

import asyncio
import fcntl
import json
import math
import os
import secrets
import signal
import sys
import time
from hashlib import sha256
from pathlib import Path

from edgeai_rescue.edge_snapshot import status
from edgeai_rescue.part2_dispatch import Dispatcher
from edgeai_rescue.part2_link import (
    LEASE, MAX_PACKET, ROSTER, SOCKET_NAME, check_command, check_state, decode, encode,
)
from edgeai_rescue.stage2_plan import plan_submission

from part2_results import export_results


def idle(mode):
    """Keep the robot at standstill until a run-specific goal is issued."""
    return {'mode': mode, 'goal': None, 'permit': None, 'traffic': 'parked'}


class Session:
    """One in-memory mission. A reconnect cannot resume a running mission."""

    def __init__(self, root, run_id, duration):
        """Bind all four sessions to one complete Stage 1 bundle."""
        snapshot = status(root, run_id)
        if not snapshot['frozen'] or not snapshot['ready'] or snapshot['frame_id'] != 'map':
            raise ValueError('Part 2 needs a frozen, fully localized four-robot submission')
        if not snapshot['targets'] or duration <= 0:
            raise ValueError('A positive duration and detected targets are required')
        self.bundle = root / 'runs' / run_id / 'submission'
        self.identity = {'run_id': run_id, 'map_revision': snapshot['map_revision'],
                         'submission_sha256': sha256((self.bundle.parent / 'frozen.sha256').read_bytes()).hexdigest()}
        self.snapshot = snapshot
        self.session = secrets.token_hex(16)
        self.directory = self.bundle.parent / 'part2' / self.session
        self.duration = duration
        self.clients, self.states, self.received, self.waiting = {}, {}, {}, {}
        self.mode = 'WAIT'
        self.prompt = self.reason = self.dispatch = self.planner = self.log = None
        self.start_wall = self.start_ns = self.last_round = None
        self.finished = asyncio.Event()
        self.previous = None
        self.progress = {}

    def stop(self, reason):
        """Latch stop before waking any outstanding request."""
        if self.finished.is_set():
            return
        self.mode, self.reason = 'STOP', reason
        self.end_ns = time.time_ns()
        self.finished.set()
        for future in self.waiting.values():
            if not future.done():
                future.set_result(idle('STOP'))
        self.waiting.clear()
        print(f'STOP — {reason}', flush=True)

    def readiness(self):
        """Compare every stationary, live base estimate with its own retained Part 1 pose."""
        now, wall = time.time_ns(), time.monotonic()
        result = {}
        for robot in ROSTER:
            state = self.states.get(robot)
            if robot not in self.clients or state is None:
                result[robot] = 'offline'
            elif not state['ready']:
                result[robot] = 'waiting for sensors and Nav2'
            elif wall - self.received[robot] > LEASE or not 0 <= now - state['stamp_ns'] <= 500_000_000:
                result[robot] = 'stale or unsynchronized clock'
            elif (state['status'] != 'IDLE' or state['route'] or state['stopped_s'] < .5
                  or state['linear'] > .01 or abs(state['angular']) > .02):
                result[robot] = 'waiting for standstill'
            else:
                start = self.snapshot['robots'][robot]['pose']
                x, y, yaw = state['pose']
                if (math.hypot(x-start['x'], y-start['y']) > .20
                        or abs(math.remainder(yaw-start['yaw'], math.tau)) > .35):
                    result[robot] = 'localization disagrees with Part 1'
        return result

    def show(self, summary):
        """Print robot changes without repeating the same state on every tick."""
        if summary != self.previous:
            self.previous = summary
            print(' | '.join(f'{r} {summary.get(r, "ready")}' for r in ROSTER), flush=True)

    def operator(self, line):
        """Only the local console can start. An earlier session's text cannot arm a new session."""
        if line == 'STOP':
            self.stop('Operator requested stop')
        elif self.mode == 'WAIT' and self.prompt and line == self.prompt and not self.readiness():
            self.mode = 'PLANNING'
            self.start_ns, self.start_wall = time.time_ns(), time.monotonic()
            self.directory.mkdir(mode=0o700, parents=True)
            self.log = (self.directory / 'events.jsonl').open('x')
            self.planner = asyncio.create_task(self.plan())
            print(f'Part 2 started. Type STOP to end. Evidence at {self.directory}', flush=True)
        else:
            print('No start accepted. Wait for all four agents and enter the current START code.', flush=True)

    async def plan(self):
        """Recompute from measured starts. Never execute editable coordinates from the preview."""
        starts = {r: state['pose'] for r, state in self.states.items()}
        plan = await asyncio.to_thread(plan_submission, self.bundle, live_poses=starts)
        if self.finished.is_set():
            return
        current = status(self.bundle.parents[2], self.identity['run_id'])
        digest = sha256((self.bundle.parent / 'frozen.sha256').read_bytes()).hexdigest()
        if current != self.snapshot or digest != self.identity['submission_sha256']:
            raise ValueError('Stage 1 submission changed after initialization')
        if plan['map_revision'] != self.identity['map_revision'] or self.readiness():
            raise ValueError('Lost the verified map or ready fleet while planning')
        plan.update(self.identity, initial_poses=starts)
        (self.directory / 'plan.json').write_text(json.dumps(plan, indent=2, allow_nan=False) + '\n')
        self.dispatch = Dispatcher(plan, started_ns=self.start_ns)
        self.assigned_s = (time.time_ns() - self.start_ns) / 1e9
        for task in plan['tasks']:
            print(f"{task['target_id']} → {', '.join(task['goals'])}", flush=True)
        if plan['skipped']:
            print('Unassigned targets', plan['skipped'], flush=True)
        self.last_round = time.monotonic()
        self.mode = 'RUN'

    def record(self, now, commands):
        """Retain measured feedback, assignments and route-specific permission decisions."""
        observations = {}
        for robot, state in self.states.items():
            observations[robot] = {k: v for k, v in state.items() if k not in ('route', 'clearance')}
            observations[robot]['route_id'] = (state['route'] or {}).get('id')
            clearance = state.get('clearance')
            if isinstance(clearance, dict):
                observations[robot]['costmap_ns'] = clearance.get('stamp_ns')
        tasks = self.dispatch.results['tasks']
        progress = {name: (t['state'], int(t['held_s'])) for name, t in tasks.items()}
        event = {'elapsed_s': (now - self.start_ns)/1e9, 'robots': observations, 'commands': commands,
                 'ranks': self.dispatch.policy.ranks, 'swaps': self.dispatch.policy.swaps,
                 'tasks': {name: (t['state'], t['held_s']) for name, t in tasks.items()}}
        self.log.write(json.dumps(event, allow_nan=False) + '\n')
        self.log.flush()
        for name, (phase, seconds) in progress.items():
            if self.progress.get(name) != progress[name]:
                duration = f" {tasks[name]['held_s']:.2f} s" if phase in ('HOLDING', 'COMPLETED') else ''
                print(f'{name} {phase}{duration}', flush=True)
        self.progress = progress
        self.show({r: f"{(c['goal'] or {}).get('target_id', 'idle')} {self.states[r]['status']} {c['traffic']}"
                   for r, c in commands.items()})

    async def exchange(self, robot, state):
        """Issue permits only after one fresh observation from each of four distinct streams."""
        if self.finished.is_set():
            return idle('STOP')
        check_state(state)
        self.states[robot] = state
        self.received[robot] = time.monotonic()
        if self.mode != 'RUN':
            return idle('WAIT')
        if not state['ready']:
            self.stop(f'{robot} lost readiness')
            return idle('STOP')
        future = asyncio.get_running_loop().create_future()
        self.waiting[robot] = future
        if len(self.waiting) == len(ROSTER):
            now = time.time_ns()
            if time.monotonic()-self.last_round >= LEASE or time.monotonic()-self.start_wall >= self.duration:
                self.stop('Fleet deadline exceeded')
            elif not self.dispatch.last_tick and self.readiness():
                self.stop('Fleet moved before the first assignment')
            else:
                commands = self.dispatch.tick(now, self.states)
                for command in commands.values():
                    command['mode'] = 'RUN'
                    check_command(command)
                self.record(now, commands)
                if self.dispatch.done:
                    self.stop('All assigned tasks completed')
                elif time.monotonic()-self.start_wall >= self.duration:
                    self.stop('Time limit reached')
                elif time.monotonic()-self.last_round >= LEASE:
                    self.stop('Reservation computation exceeded the command lease')
                else:
                    self.last_round = time.monotonic()
                    for name, response in self.waiting.items():
                        response.set_result(commands[name])
                    self.waiting.clear()
        response = await future
        return idle('STOP') if self.finished.is_set() else response

    async def client(self, reader, writer):
        """Bind this channel to the frozen submission, robot, session and monotone sequence."""
        robot = None
        try:
            hello = decode(await asyncio.wait_for(reader.readline(), timeout=10.))['hello']
            name = hello['robot_id']
            if (self.mode != 'WAIT' or name not in ROSTER or name in self.clients
                    or hello != dict(self.identity, robot_id=name)):
                raise ValueError('Unknown, duplicate, late or mismatched robot')
            robot = name
            self.clients[robot] = writer
            writer.write(encode({'session': self.session, 'hello': hello}))
            await writer.drain()
            seq = 0
            while True:
                raw = await asyncio.wait_for(reader.readline(), timeout=2. if seq else 15.)
                packet = decode(raw)
                seq += 1
                if packet['session'] != self.session or type(packet['seq']) is not int or packet['seq'] != seq:
                    raise ValueError('Wrong session or stale sequence')
                command = await self.exchange(robot, packet['state'])
                writer.write(encode({'seq': seq, 'session': self.session, 'command': command}))
                await writer.drain()
                if command['mode'] == 'STOP':
                    break
        except Exception as exc:
            if robot and self.mode in ('PLANNING', 'RUN'):
                self.states.pop(robot, None)
                self.stop(f'{robot} link or execution failed — {exc}')
            elif not self.finished.is_set():
                print(f'Rejected connection or report from {robot or "unknown robot"} — {exc}', flush=True)
        finally:
            if robot:
                self.clients.pop(robot, None)
                if self.mode == 'WAIT':
                    self.prompt = None
                    self.states.pop(robot, None)
                elif not self.finished.is_set():
                    self.stop(f'{robot} disconnected')
            writer.close()

    async def monitor(self):
        """Independently withdraw the mission on a lost robot, stalled round or time limit."""
        while not self.finished.is_set():
            if self.mode == 'WAIT':
                missing = self.readiness()
                self.show(missing)
                if missing:
                    self.prompt = None
                elif self.prompt is None:
                    self.prompt = 'START ' + secrets.token_hex(3)
                    print(f'All four stationary. At the official signal type {self.prompt}', flush=True)
            elif time.monotonic()-self.start_wall >= self.duration:
                self.stop('Time limit reached')
            elif self.mode == 'PLANNING':
                if self.planner.done():
                    self.planner.result()
                if self.readiness():
                    self.stop('Fleet lost readiness during planning')
            elif time.monotonic()-self.last_round >= LEASE:
                self.stop('Missed a fleet update')
            await asyncio.sleep(.025)


async def run(root, run_id, duration):
    """Bind the Unix socket only while this operator console owns the private directory."""
    session = Session(root, run_id, duration)
    socket_path = root / SOCKET_NAME
    if socket_path.is_socket() and not socket_path.is_symlink():
        socket_path.unlink()  # A previous process exited without cleanup. The directory lock is held.
    loop = asyncio.get_running_loop()
    server = await asyncio.start_unix_server(session.client, path=socket_path, limit=MAX_PACKET)
    os.chmod(socket_path, 0o600)
    pending = bytearray()

    def console():
        try:
            data = os.read(sys.stdin.fileno(), 1024)
            if not data:
                loop.remove_reader(sys.stdin.fileno())
                session.stop('Operator console closed')
                return
            pending.extend(data)
            while b'\n' in pending:
                line, _, tail = pending.partition(b'\n')
                pending[:] = tail
                session.operator(line.decode().strip())
        except Exception as exc:
            session.stop(f'Console error — {exc}')

    try:
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            loop.add_signal_handler(sig, session.stop, sig.name)
        loop.add_reader(sys.stdin.fileno(), console)
        print(f'Part 2 waiting on Edge for run {run_id}. Type STOP to exit.', flush=True)
        await session.monitor()
    except Exception as exc:
        session.stop(str(exc))
    finally:
        session.stop('Console ended')
        loop.remove_reader(sys.stdin.fileno())
        server.close()
        await server.wait_closed()
        socket_path.unlink(missing_ok=True)
        # Deliver STOP on each next poll. Missing responses also expire the local watchdog.
        await asyncio.sleep(LEASE + .05)
        for client in tuple(session.clients.values()):
            client.close()
        if session.log:
            session.log.close()
            export_results(session)
        if session.planner:
            await asyncio.gather(session.planner, return_exceptions=True)
    if session.reason != 'All assigned tasks completed':
        raise RuntimeError(session.reason)


def serve(root: Path, run_id: str, duration: int):
    """Prevent a second console from taking over a live mission."""
    with (root / '.part2.lock').open('a') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise RuntimeError('Another Part 2 console is running') from exc
        asyncio.run(run(root, run_id, duration))
