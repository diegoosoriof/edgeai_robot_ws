"""Loopback HTTP uplink for team telemetry in the split simulation transport."""

from collections import deque
from dataclasses import dataclass, field
from http.client import HTTPConnection, HTTPException
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from queue import Empty, Full, Queue
from threading import BoundedSemaphore, Event, Lock, Thread
import time

from .edge_fleet import LOOPBACK
from .edge_wire import (LEASE_SECONDS, MAX_FRAME, MAX_QUEUE, WIRE_VERSION, LinkError, decode_json,
                        development_port, fields, positive_int, real)


STATE_PATH = '/team/robot-state'
HTTP_TIMEOUT = .25


@dataclass
class TelemetrySession:
    revision: str
    session: str
    sequence: int = 0
    pending: deque = field(default_factory=lambda: deque(maxlen=MAX_QUEUE))


class TelemetryHandler(BaseHTTPRequestHandler):
    protocol_version = 'HTTP/1.1'

    def setup(self):
        self.request.settimeout(HTTP_TIMEOUT)
        super().setup()

    def do_POST(self):
        try:
            if self.path != STATE_PATH:
                self.respond(404)
                return
            lengths = self.headers.get_all('Content-Length', [])
            if self.headers.get('Transfer-Encoding') or len(lengths) != 1:
                self.respond(400)
                return
            size = int(lengths[0])
            if not 0 < size <= MAX_FRAME:
                self.respond(413)
                return
            payload = self.rfile.read(size)
            if len(payload) != size:
                raise LinkError('Truncated telemetry body')
            self.server.receiver.admit(decode_json(payload), time.monotonic())
        except (LinkError, ValueError):
            self.respond(400)
        except OSError:
            self.close_connection = True
        else:
            self.respond(204)

    def respond(self, status):
        self.send_response(status)
        self.send_header('Content-Length', '0')
        if status != 204:
            self.send_header('Connection', 'close')
            self.close_connection = True
        self.end_headers()

    def log_message(self, format, *args):
        pass


class TelemetryServer(ThreadingHTTPServer):
    request_queue_size = 12

    def __init__(self, address, receiver):
        self.receiver = receiver
        self._slots = BoundedSemaphore(8)
        super().__init__(address, TelemetryHandler)

    def process_request(self, request, client_address):
        if self._slots.acquire(blocking=False):
            try:
                super().process_request(request, client_address)
            except BaseException:
                self._slots.release()
                raise
        else:
            self.shutdown_request(request)

    def process_request_thread(self, request, client_address):
        try:
            super().process_request_thread(request, client_address)
        finally:
            self._slots.release()


class TelemetryReceiver:
    """Admit only packets for the session identified by the command connection."""

    def __init__(self, address):
        if address[0] != LOOPBACK:
            raise ValueError('Simulation telemetry must listen on loopback')
        if address[1]:
            development_port(address[1])
        self.sessions = {}
        self._lock = Lock()
        self.server = TelemetryServer(address, self)
        self.address = self.server.server_address
        self._worker = Thread(target=self.server.serve_forever, kwargs={'poll_interval': .02}, daemon=True)
        self._worker.start()

    def register(self, robot, revision, session):
        with self._lock:
            self.sessions[robot] = TelemetrySession(revision, session)

    def unregister(self, robot):
        with self._lock:
            self.sessions.pop(robot, None)

    def admit(self, packet, received):
        fields(packet, 'version robot map session seq produced state')
        if (type(packet['version']) is not int or packet['version'] != WIRE_VERSION
                or not isinstance(packet['robot'], str) or not positive_int(packet['seq'])
                or not real(packet['produced']) or not 0. <= received - packet['produced'] < LEASE_SECONDS
                or not isinstance(packet['state'], dict)):
            raise LinkError('Invalid or stale telemetry envelope')
        with self._lock:
            session = self.sessions.get(packet['robot'])
            if session is None or packet['map'] != session.revision or packet['session'] != session.session:
                raise LinkError('Wrong telemetry identity, map or session')
            if packet['seq'] <= session.sequence:
                raise LinkError('Replayed or regressed telemetry sequence')
            session.sequence = packet['seq']
            session.pending.append(packet)

    def drain(self, robot):
        with self._lock:
            session = self.sessions.get(robot)
            if session is None:
                return []
            packets = list(session.pending)
            session.pending.clear()
            return packets

    def close(self):
        self.server.shutdown()
        self.server.server_close()
        self._worker.join()


class HttpPublisher:
    """Keep the latest unsent sample while an independent worker performs POST."""

    def __init__(self, address, path):
        if address[0] != LOOPBACK:
            raise ValueError('Simulation HTTP publications must use loopback')
        development_port(address[1])
        self._pending = Queue(1)
        self._closed = Event()
        self._worker = Thread(target=self._run, args=(address, path), daemon=True)
        self._worker.start()

    def publish(self, row):
        try:
            self._pending.put_nowait(row)
        except Full:
            try:
                self._pending.get_nowait()
            except Empty:
                pass  # The worker already took that sample.
            self._pending.put_nowait(row)

    def _run(self, address, path):
        connection = HTTPConnection(*address, timeout=HTTP_TIMEOUT)
        try:
            while not self._closed.is_set():
                try:
                    row = self._pending.get(timeout=.05)
                except Empty:
                    continue
                if self._closed.is_set():
                    break
                try:
                    body = json.dumps(row, allow_nan=False, separators=(',', ':')).encode()
                    if len(body) > MAX_FRAME:
                        continue
                    connection.request('POST', path, body=body, headers={'Content-Type': 'application/json'})
                    reply = connection.getresponse()
                    # The simulation endpoints send empty 2xx responses. Close on error.
                    if not 200 <= reply.status < 300 or reply.length != 0:
                        connection.close()
                    else:
                        reply.read()
                except (OSError, HTTPException, ValueError):
                    connection.close()
                    # Progress can only acknowledge a telemetry sequence that Edge processed.
        finally:
            connection.close()

    def close(self):
        self._closed.set()
        self._worker.join()
