"""Loopback-only fixtures for documented PING, STOP and POST /odom behavior."""

import argparse
from contextlib import ExitStack
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import socket
from socketserver import BaseRequestHandler, ThreadingTCPServer
from threading import Lock, Thread
import time

from .edge_fleet import LOOPBACK, profile_endpoint, validate_robot_id
from .edge_wire import ORGANIZER_PORTS, real


MAX_RECORD = 4096
TIMEOUT = 3.


def read_record(sock):
    deadline = time.monotonic() + TIMEOUT
    data = b''
    while len(data) < MAX_RECORD:
        remaining = deadline - time.monotonic()
        if remaining <= 0.:
            raise TimeoutError('Diagnostic reply deadline expired')
        sock.settimeout(remaining)
        part = sock.recv(MAX_RECORD - len(data))
        if not part:
            break
        data += part
        if b'\n' in data:
            record, rest = data.split(b'\n', 1)
            if rest:
                raise ValueError('Expected one diagnostic record')
            return json.loads(record)
    raise ValueError('Missing or oversized diagnostic record')


def send_record(sock, row):
    sock.sendall(json.dumps(row, allow_nan=False).encode() + b'\n')


def request(endpoint, robot, command):
    """Query the local emulator using its synthetic response fields."""
    address = profile_endpoint(endpoint)
    validate_robot_id(robot)
    if command not in ('PING', 'STOP'):
        raise ValueError('Diagnostic command must be PING or STOP')
    with socket.create_connection(address, timeout=TIMEOUT) as sock:
        send_record(sock, {'command': command})
        reply = read_record(sock)
    expected = {'robot_id': robot, 'status': 'OK',
                'message': 'PONG' if command == 'PING' else 'Stop command published'}
    if reply != expected:
        raise ValueError('Wrong emulator identity or acknowledgement')
    return reply


class FixtureCommandHandler(BaseRequestHandler):
    def handle(self):
        try:
            command = read_record(self.request)
            if command == {'command': 'PING'}:
                message = 'PONG'
            elif command == {'command': 'STOP'}:
                self.server.emulator.record_stop(self.server.robot)
                message = 'Stop command published'
            else:
                send_record(self.request, {'status': 'ERROR'})
                return
            send_record(self.request, {'robot_id': self.server.robot, 'status': 'OK', 'message': message})
        except (OSError, ValueError):
            return


class FixtureOdometryHandler(BaseHTTPRequestHandler):
    def setup(self):
        self.request.settimeout(TIMEOUT)
        super().setup()

    def do_POST(self):
        if self.path != '/odom':
            self.send_error(404)
            return
        try:
            length = int(self.headers.get('Content-Length', '0'))
            if not 0 < length <= MAX_RECORD:
                self.send_error(413)
                return
            self.server.emulator.record_odometry(json.loads(self.rfile.read(length)))
        except (OSError, ValueError):
            self.send_error(400)
            return
        self.send_response(204)
        self.end_headers()

    def log_message(self, format, *args):
        pass  # The fixture does not retain HTTP request data.


class LocalOrganizerEmulator:
    """Synthetic receive counters and zero-Twist records for local tests."""

    def __init__(self, robots):
        robots = tuple(map(validate_robot_id, robots))
        if not 1 <= len(robots) <= 4 or len(set(robots)) != len(robots):
            raise ValueError('Choose one to four distinct emulator identities')
        self._stop = dict.fromkeys(robots)
        self._received = dict.fromkeys(robots, 0)
        self._lock = Lock()

    def record_stop(self, robot):
        with self._lock:
            self._stop[robot] = (0.,) * 6

    def record_odometry(self, row):
        if (not isinstance(row, dict) or set(row) != {'robot_id', 'x', 'y', 'yaw'}
                or not isinstance(row['robot_id'], str) or row['robot_id'] not in self._received
                or not all(real(row[field]) for field in ('x', 'y', 'yaw'))):
            raise ValueError('Invalid synthetic odometry')
        with self._lock:
            self._received[row['robot_id']] += 1

    def snapshot(self):
        with self._lock:
            return {'received': self._received.copy(), 'stop_twist': self._stop.copy()}

    @staticmethod
    def _serve(stack, kind, handler):
        for _ in range(8):
            server = kind((LOOPBACK, 0), handler)
            if server.server_address[1] not in ORGANIZER_PORTS:
                break
            server.server_close()
        else:
            raise OSError('No unreserved ephemeral diagnostic port was available')
        server.daemon_threads = True
        stack.callback(server.server_close)
        return server

    @staticmethod
    def _start(stack, server):
        thread = Thread(target=server.serve_forever, kwargs={'poll_interval': .05}, daemon=True)
        thread.start()
        stack.callback(thread.join)
        stack.callback(server.shutdown)

    def __enter__(self):
        with ExitStack() as stack:
            http = self._serve(stack, ThreadingHTTPServer, FixtureOdometryHandler)
            http.emulator = self
            self.odom_url = f'http://{LOOPBACK}:{http.server_address[1]}/odom'
            self._start(stack, http)
            self.endpoints = {}
            for robot in self._received:
                command = self._serve(stack, ThreadingTCPServer, FixtureCommandHandler)
                command.robot, command.emulator = robot, self
                self.endpoints[robot] = f'{LOOPBACK}:{command.server_address[1]}'
                self._start(stack, command)
            self._stack = stack.pop_all()
        return self

    def __exit__(self, *exc):
        self._stack.close()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='operation', required=True)
    emulator = sub.add_parser('emulate')
    emulator.add_argument('robots', nargs='+')
    for action in ('ping', 'stop'):
        command = sub.add_parser(action)
        command.add_argument('robot')
        command.add_argument('endpoint')
    args = parser.parse_args(argv)
    try:
        if args.operation == 'emulate':
            with LocalOrganizerEmulator(args.robots) as server:
                print(json.dumps({'mode': 'local_emulator', 'odom_url': server.odom_url,
                                  'control_endpoints': server.endpoints}), flush=True)
                try:
                    while True:
                        time.sleep(1.)
                except KeyboardInterrupt:
                    print(json.dumps(server.snapshot()))
        else:
            print(json.dumps(request(args.endpoint, args.robot, args.operation.upper())))
    except (OSError, ValueError) as error:
        parser.exit(1, f'Diagnostic failed: {error}\n')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
