"""Bounded, nonblocking NDJSON for each robot's Edge development link."""

from collections import deque
from hashlib import sha256
import json
import math
from queue import Empty, Queue
import struct
from threading import Event, Lock, Thread

from .edge_coordinator import BackupGoal, NavigationGoal, NavigationReport, NavigationStatus, RobotObservation
from .geometry import Pose2D
from .verification import LocalizedPose, MeasuredVelocity


DEFAULT_PORT = 18868
WIRE_VERSION = 3
LEASE_SECONDS = 1.
HANDSHAKE_SECONDS = 3.
MAX_FRAME = 8192
MAX_QUEUE = 16
MAX_RECEIVE_FRAMES = 32
ORGANIZER_PORTS = {8765, 8767, 8768, 8777, 8787, 8797}


class LinkError(RuntimeError):
    pass


def real(value):
    return type(value) in (int, float) and abs(value) <= 1e12 and math.isfinite(value)


def positive_int(value):
    return type(value) is int and 0 < value < 2**53


def identifier(value):
    return isinstance(value, str) and 0 < len(value) <= 128


def development_port(value):
    value = int(value)
    if not 1024 <= value <= 65535 or value in ORGANIZER_PORTS:
        raise ValueError('Choose an unreserved development port between 1024 and 65535')
    return value


def map_revision(grid, frame):
    """Hash the actual occupancy grid, including its map frame and geometry."""
    origin = grid.origin
    # ROS supplies resolution as float32 and the PGM YAML supplies a decimal.
    metadata = struct.pack('!IIfddd', *grid.data.shape, grid.resolution, origin.x, origin.y, origin.yaw)
    return sha256(frame.encode() + b'\0' + metadata + grid.data.astype('int8').tobytes()).hexdigest()


def fields(data, keys):
    if not isinstance(data, dict) or set(data) != set(keys.split()):
        raise LinkError(f'Expected fields: {keys}')


def pose_values(data):
    if not isinstance(data, list) or len(data) != 3 or not all(map(real, data)):
        raise LinkError('Invalid map pose')
    return Pose2D(*data)


def unpack_goal(data, robot, frame):
    fields(data, 'seen id frame pose label')
    if (not positive_int(data['seen']) or not positive_int(data['id']) or data['frame'] != frame
            or not identifier(data['label'])):
        raise LinkError('Invalid goal')
    return NavigationGoal(data['id'], robot, frame, pose_values(data['pose']), data['label'])


def unpack_backup(data, robot, frame, max_distance):
    fields(data, 'seen id frame distance')
    if (not positive_int(data['seen']) or not positive_int(data['id']) or data['frame'] != frame
            or not real(data['distance']) or not 0. < data['distance'] <= max_distance):
        raise LinkError('Invalid departure goal')
    return BackupGoal(data['id'], robot, frame, data['distance'])


def pack_observation(observation):
    if observation is None or observation.estimate is None:
        return None
    estimate = observation.estimate
    return {'stamp': observation.stamp, 'frame': observation.frame, 'available': observation.available,
            'localized': observation.localized, 'pose': [estimate.pose.x, estimate.pose.y, estimate.pose.yaw],
            'tf_stamp': estimate.tf_stamp, 'pose_stamp': estimate.pose_stamp, 'scan_stamp': estimate.scan_stamp,
            'xy_variance': estimate.xy_variance, 'yaw_variance': estimate.yaw_variance,
            'velocity': vars(observation.velocity) if observation.velocity is not None else None}


def unpack_observation(data, action):
    report = None
    if action is not None:
        fields(action, 'id status uuid distance_remaining traffic_waiting')
        if (not positive_int(action['id']) or action['status'] not in tuple(NavigationStatus)
                or not (action['uuid'] is None or identifier(action['uuid']))
                or not (action['distance_remaining'] is None or real(action['distance_remaining']))
                or type(action['traffic_waiting']) is not bool
                or (action['traffic_waiting'] and action['status'] != NavigationStatus.ACTIVE)):
            raise LinkError('Invalid action report')
        report = NavigationReport(action['id'], NavigationStatus(action['status']), action['traffic_waiting'])
    if data is None:
        return None
    fields(data, 'stamp frame available localized pose tf_stamp pose_stamp scan_stamp xy_variance yaw_variance velocity')
    numbers = ('stamp', 'tf_stamp', 'pose_stamp', 'scan_stamp', 'xy_variance', 'yaw_variance')
    if (not identifier(data['frame']) or not all(real(data[key]) for key in numbers)
            or not all(type(data[key]) is bool for key in ('available', 'localized'))):
        raise LinkError('Invalid robot observation')
    estimate = LocalizedPose(pose_values(data['pose']), *(data[key] for key in numbers[1:]))
    velocity = data['velocity']
    if velocity is not None:
        fields(velocity, 'stamp linear_speed angular_speed')
        if not all(real(value) and value >= 0. for value in velocity.values()):
            raise LinkError('Invalid measured velocity')
        velocity = MeasuredVelocity(**velocity)
    return RobotObservation(data['stamp'], data['frame'], data['available'], data['localized'], estimate, report, velocity)


def unpack_progress(data):
    fields(data, 'seen clock state moving_robots active run_id')
    active, moving = data['active'], data['moving_robots']
    if (not identifier(data['run_id']) or not positive_int(data['seen']) or not real(data['clock']) or data['clock'] < 0.
            or data['state'] not in ('WAITING_FOR_READY', 'WAITING_FOR_PLAN', 'EXECUTING', 'COMPLETED', 'FAILED', 'STOPPED')
            or not isinstance(moving, list) or len(moving) > 4 or not all(map(identifier, moving))
            or len(set(moving)) != len(moving) or not isinstance(active, dict) or len(active) > 4
            or any(not identifier(target) or not isinstance(robots, list) or not 1 <= len(robots) <= 4
                   or not all(map(identifier, robots)) or len(set(robots)) != len(robots)
                   for target, robots in active.items())
            or ((moving or active) and data['state'] != 'EXECUTING')):
        raise LinkError('Invalid mission progress')
    return data


def _unique_pairs(pairs):
    value = dict(pairs)
    if len(value) != len(pairs):
        raise ValueError('Duplicate JSON keys')
    return value


def decode_json(payload):
    try:
        return json.loads(payload, object_pairs_hook=_unique_pairs)
    except (ValueError, RecursionError) as error:
        raise LinkError('Malformed JSON') from error


class Link:
    """One socket and one session. Each poll performs bounded, nonblocking I/O."""

    def __init__(self, sock, robot, revision, session=None):
        self.socket = sock
        self.socket.setblocking(False)
        self.robot, self.revision, self.session = robot, revision, session
        self.sent = self.received = 0
        self.incoming, self.outgoing = bytearray(), deque()

    def close(self):
        self.socket.close()

    def send(self, kind, **data):
        if self.session is None or len(self.outgoing) >= MAX_QUEUE:
            raise LinkError('Session unavailable or send queue full')
        seq = self.sent + 1
        frame = {'version': WIRE_VERSION, 'robot': self.robot, 'map': self.revision, 'session': self.session,
                 'seq': seq, 'kind': kind, 'data': data}
        try:
            payload = json.dumps(frame, allow_nan=False, separators=(',', ':')).encode() + b'\n'
        except (ValueError, TypeError) as error:
            raise LinkError('Cannot encode frame') from error
        if len(payload) > MAX_FRAME:
            raise LinkError('Frame too large')
        self.outgoing.append(memoryview(payload))
        self.sent = seq
        return seq

    def _decode(self, payload):
        frame = decode_json(payload)
        fields(frame, 'version robot map session seq kind data')
        if (type(frame['version']) is not int or frame['version'] != WIRE_VERSION or frame['robot'] != self.robot
                or frame['map'] != self.revision or not identifier(frame['session'])
                or not positive_int(frame['seq']) or frame['seq'] != self.received + 1
                or not identifier(frame['kind']) or not isinstance(frame['data'], dict)):
            raise LinkError('Wrong identity, map, version or sequence')
        if ((frame['kind'] == 'hello') != (self.received == 0)
                or (self.session is not None and frame['session'] != self.session)):
            raise LinkError('Wrong session or unexpected handshake')
        self.session = frame['session']
        self.received = frame['seq']
        return frame['kind'], frame['data']

    def poll(self, receive_limit=MAX_RECEIVE_FRAMES):
        for _ in range(MAX_QUEUE):
            if not self.outgoing:
                break
            try:
                sent = self.socket.send(self.outgoing[0])
            except BlockingIOError:
                break
            if not sent:
                raise LinkError('Socket closed while sending')
            if sent < len(self.outgoing[0]):
                self.outgoing[0] = self.outgoing[0][sent:]
                break
            self.outgoing.popleft()
        if not receive_limit:
            return []
        # Drain complete buffered frames before reading another bounded chunk.
        if b'\n' not in self.incoming:
            try:
                chunk = self.socket.recv(MAX_FRAME * 2)
            except BlockingIOError:
                return []
            if not chunk:
                raise LinkError('Peer disconnected')
            self.incoming.extend(chunk)
        lines = self.incoming.split(b'\n', receive_limit)
        self.incoming = lines.pop()
        if ((len(self.incoming) >= MAX_FRAME and b'\n' not in self.incoming)
                or any(len(line) >= MAX_FRAME for line in lines)):
            raise LinkError('Receive frame too large')
        return [self._decode(line) for line in lines]


class CommandConnection:
    """Run the existing wire protocol on a worker with bounded mailboxes."""

    def __init__(self, sock, robot, revision, session=None):
        self.robot, self.revision, self.session = robot, revision, session
        self.sent = self.received = 0
        self._outgoing = deque()
        self._send_lock = Lock()
        self._incoming = Queue(MAX_RECEIVE_FRAMES)
        self._closed = Event()
        self._error = None
        self._worker = Thread(target=self._run, args=(sock, session), daemon=True)
        self._worker.start()

    def _check(self):
        if self._error is not None:
            raise self._error
        if self._closed.is_set():
            raise LinkError('Command connection closed')

    def send(self, kind, **data):
        self._check()
        with self._send_lock:
            if kind in ('state', 'progress') and self._outgoing and self._outgoing[-1][0] == kind:
                # The worker has not assigned this snapshot its TCP sequence yet.
                self._outgoing[-1] = (kind, data)
            else:
                if len(self._outgoing) == MAX_QUEUE:
                    raise LinkError('Command send queue full')
                self._outgoing.append((kind, data))
                self.sent += 1
            return self.sent

    def poll(self):
        self._check()
        frames = []
        for _ in range(MAX_RECEIVE_FRAMES):
            try:
                self.received, self.session, frame = self._incoming.get_nowait()
            except Empty:
                break
            frames.append(frame)
        return frames

    def _run(self, sock, session):
        try:
            link = Link(sock, self.robot, self.revision, session)
            while not self._closed.is_set():
                for _ in range(MAX_QUEUE - len(link.outgoing)):
                    with self._send_lock:
                        if not self._outgoing:
                            break
                        kind, data = self._outgoing.popleft()
                    link.send(kind, **data)
                frames = link.poll(MAX_RECEIVE_FRAMES - self._incoming.qsize())
                for sequence, frame in enumerate(frames, link.received - len(frames) + 1):
                    self._incoming.put_nowait((sequence, link.session, frame))
                self._closed.wait(.004)
        except (OSError, LinkError) as error:
            self._error = error
        finally:
            sock.close()

    def close(self):
        self._closed.set()

    def join(self):
        self._worker.join()


class CommandListener:
    """Accept on a worker and hold at most one connection awaiting a session."""

    def __init__(self, listener):
        self._listener = listener
        self._pending = Queue(1)
        self._closed = Event()
        self._error = None
        self._worker = Thread(target=self._run, daemon=True)
        self._worker.start()

    def accept(self):
        if self._error is not None:
            raise self._error
        try:
            return self._pending.get_nowait()
        except Empty:
            raise BlockingIOError from None

    def _run(self):
        try:
            while not self._closed.is_set():
                if not self._pending.full():
                    try:
                        connection = self._listener.accept()
                    except BlockingIOError:
                        pass
                    else:
                        self._pending.put_nowait(connection)
                self._closed.wait(.01)
        except OSError as error:
            self._error = error
        finally:
            self._listener.close()
            if not self._pending.empty():
                self._pending.get_nowait()[0].close()

    def close(self):
        self._closed.set()
        self._worker.join()
