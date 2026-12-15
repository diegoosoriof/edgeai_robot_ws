"""One ordered request/reply stream per robot, carried entirely inside the team SSH login."""

import json
import math
import os
import re
import select
import shlex
import subprocess
import time

from edgeai_aruco.stage1_upload import edge_root, ssh_arguments


ROSTER = ('robot1', 'robot2', 'robot3', 'robot4')
MAX_PACKET = 512 * 1024
LEASE = .4
SOCKET_NAME = '.part2.sock'
IDENTITY = ('robot_id', 'run_id', 'map_revision', 'submission_sha256')
# On Edge the remote SSH process connects only to a team-private Unix socket.
# No incoming network port on the robot or Edge and no forwarding configuration.
_RELAY = """
import os, socket, sys
from pathlib import Path
os.chdir(sys.argv[1] or Path.home() / 'edgeai-stage1')
with socket.socket(socket.AF_UNIX) as sock:
    sock.settimeout(10)
    sock.connect('.part2.sock')
    stream = sock.makefile('rb')
    for line in sys.stdin.buffer:
        sock.sendall(line)
        reply = stream.readline()
        if not reply:
            break
        sys.stdout.buffer.write(reply)
        sys.stdout.buffer.flush()
"""


def encode(message):
    """Emit one finite JSON object per line, bounded even for long paths."""
    raw = json.dumps(message, separators=(',', ':'), allow_nan=False).encode() + b'\n'
    if len(raw) > MAX_PACKET:
        raise ValueError('Part 2 packet too large')
    return raw


def decode(raw):
    """Reject missing frames and unknown packet shapes before processing state."""
    if not raw or len(raw) > MAX_PACKET or not raw.endswith(b'\n'):
        raise ValueError('Incomplete Part 2 frame')
    value = json.loads(raw)
    if not isinstance(value, dict):
        raise ValueError('Expected a Part 2 object')
    return value


def finite(value):
    """Numbers on the wire exclude booleans and nonfinite values."""
    return type(value) in (int, float) and math.isfinite(value)


def pose(values):
    """Check a map-frame planar pose."""
    return isinstance(values, list) and len(values) == 3 and all(map(finite, values))


def ident(value):
    """Goal and route stamps must fit the signed Nav2 permission message."""
    return type(value) is int and 0 < value < 2**63


def check_state(state):
    """Validate measurements, action correlation and a candidate Nav2 path on Edge."""
    if not isinstance(state, dict) or type(state.get('ready')) is not bool or not ident(state.get('stamp_ns')):
        raise ValueError('Invalid robot state')
    if state['ready'] or state.get('pose') is not None:
        if not pose(state['pose']):
            raise ValueError('Invalid map pose')
    if any(not finite(state.get(k)) for k in ('linear', 'angular', 'stopped_s')) or state['linear'] < 0:
        raise ValueError('Invalid measured velocity or standstill')
    action = state.get('status')
    if action not in ('IDLE', 'PENDING', 'ACTIVE', 'SUCCEEDED', 'FAILED', 'REJECTED', 'CANCELED'):
        raise ValueError('Invalid action status')
    if (state['goal_id'] is not None if action == 'IDLE' else not ident(state['goal_id'])):
        raise ValueError('Invalid action ID')
    route = state['route']
    if route is not None:
        if (not isinstance(route, dict) or not ident(route.get('id')) or not ident(route.get('goal_id'))
                or route['goal_id'] != state['goal_id'] or not isinstance(route.get('poses'), list)
                or not 1 <= len(route['poses']) <= 4096 or not all(map(pose, route['poses']))):
            raise ValueError('Invalid route or goal mismatch')


def check_command(command):
    """Reject commands that might release motion without the matching run and path."""
    mode = command['mode']
    goal, permit = command['goal'], command['permit']
    if mode not in ('WAIT', 'RUN', 'STOP') or (mode != 'RUN' and (goal is not None or permit is not None)):
        raise ValueError('Invalid execution mode')
    if goal is not None and (not isinstance(goal, dict) or not ident(goal.get('id')) or not pose(goal.get('pose'))
                             or not isinstance(goal.get('target_id'), str) or not goal['target_id']):
        raise ValueError('Invalid navigation goal')
    if permit is not None and (goal is None or not isinstance(permit, dict) or not ident(permit.get('route_id'))
                               or type(permit.get('granted')) is not bool or type(permit.get('first_pose')) is not int
                               or not 0 <= permit['first_pose'] < 4096):
        raise ValueError('Invalid reservation')


class RobotLink:
    """Issue at most one outstanding observation and reject late or replayed replies."""

    def __init__(self, edge_ssh, robot_id, run_id, map_revision, *, submission_sha256):
        """Bind the SSH channel to this one robot and its verified download."""
        command = shlex.join(['python3', '-u', '-c', _RELAY, edge_root()])
        self.process = subprocess.Popen(ssh_arguments(edge_ssh, command), stdin=subprocess.PIPE,
                                        stdout=subprocess.PIPE, bufsize=0)
        self.sequence = 0
        try:
            for stream in (self.process.stdin, self.process.stdout):
                os.set_blocking(stream.fileno(), False)
            hello = dict(zip(IDENTITY, (robot_id, run_id, map_revision, submission_sha256)))
            answer = self._request({'hello': hello}, 10.)
            self.session = answer.get('session')
            if (answer.get('hello') != hello or not isinstance(self.session, str)
                    or not re.fullmatch('[a-f0-9]{32}', self.session)):
                raise RuntimeError('Edge rejected this robot or frozen submission')
        except BaseException:
            self.close()
            raise

    def _request(self, packet, timeout):
        deadline = time.monotonic() + timeout
        source, sink = self.process.stdout, self.process.stdin
        outgoing = memoryview(encode(packet))
        incoming = bytearray()
        while outgoing:
            if not select.select([], [sink], [], max(0., deadline-time.monotonic()))[1]:
                raise TimeoutError('Edge send timeout')
            outgoing = outgoing[os.write(sink.fileno(), outgoing):]
        while not incoming.endswith(b'\n'):
            if not select.select([source], [], [], max(0., deadline-time.monotonic()))[0]:
                raise TimeoutError('Edge reply timeout')
            block = os.read(source.fileno(), 8192)
            if not block or len(incoming) + len(block) > MAX_PACKET:
                raise RuntimeError('Edge disconnected or invalid reply length')
            incoming.extend(block)
        if time.monotonic() > deadline:
            raise TimeoutError('Late Edge command')
        return decode(incoming)

    def exchange(self, state):
        """Return only the reply for this exact session, robot and fresh observation."""
        self.sequence += 1
        try:
            answer = self._request({'session': self.session, 'seq': self.sequence, 'state': state}, LEASE)
            if (answer.get('session') != self.session or type(answer.get('seq')) is not int
                    or answer['seq'] != self.sequence):
                raise ValueError('Wrong Edge sequence or session')
            command = answer['command']
            check_command(command)
            return command
        except (KeyError, TypeError, ValueError, RecursionError) as error:
            raise RuntimeError('Invalid Edge response') from error

    def close(self):
        """Retire only this process and channel, preserving the caller's SSH master."""
        if self.process.poll() is None:
            self.process.terminate()
            try:
                self.process.wait(timeout=1.)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()
        self.process.stdin.close()
        self.process.stdout.close()
