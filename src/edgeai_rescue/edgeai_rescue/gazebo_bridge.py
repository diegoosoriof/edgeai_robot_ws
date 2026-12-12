"""One robot's ROS/Nav2 bridge for the separate-process Edge demonstration."""

from collections import deque
from dataclasses import replace
import socket
import time
import uuid

from .edge_fleet import LOOPBACK
from .edge_wire import (DEFAULT_PORT, HANDSHAKE_SECONDS, LEASE_SECONDS, WIRE_VERSION, CommandConnection, CommandListener,
                        LinkError, development_port, fields, identifier, map_revision, pack_observation, positive_int,
                        unpack_backup, unpack_goal, unpack_progress)
from .gazebo_edge import GazeboRosNode, occupancy_grid, run_ros_node
from .http_telemetry import HttpPublisher, STATE_PATH
from .ros_support import yaw


class CommandLease:
    """Measure freshness against recent bridge challenges on the local monotonic clock."""

    def __init__(self, now):
        self.deadline = now + HANDSHAKE_SECONDS
        self.states = deque(maxlen=32)
        self.last_seen = 0
        self.progress = None

    def alive(self, now):
        return now < self.deadline

    def recent(self, sequence, now):
        return any(seq == sequence and 0. <= now - sent < LEASE_SECONDS for seq, sent in self.states)

    def renew(self, progress, now):
        seen = progress['seen']
        if (not self.alive(now) or seen <= self.last_seen or not self.recent(seen, now)
                or (self.progress is not None and progress['clock'] < self.progress['clock'])):
            raise LinkError('Expired or replayed progress heartbeat')
        self.last_seen, self.progress = seen, progress
        self.deadline = now + LEASE_SECONDS


class GazeboBridgeNode(GazeboRosNode):
    def __init__(self):
        super().__init__('rescue_gazebo_bridge', 'edge_bridge.jsonl')
        host = self.declare_parameter('bridge_host', '127.0.0.1').value
        port = development_port(self.declare_parameter('bridge_port', DEFAULT_PORT).value)
        telemetry_port = self.declare_parameter('telemetry_port', 0).value
        fixture_port = self.declare_parameter('organizer_odom_fixture_port', 0).value
        if telemetry_port and host != LOOPBACK:
            raise ValueError('Split simulation command endpoints must be loopback')
        telemetry_port = development_port(telemetry_port) if telemetry_port else None
        fixture_port = development_port(fixture_port) if fixture_port else None
        self.publish_fleet_progress = self.declare_parameter('publish_fleet_progress', True).value
        socket.inet_pton(socket.AF_INET, host)
        listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        try:
            listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            listener.bind((host, port))
            listener.listen(1)
            listener.setblocking(False)
        except OSError:
            listener.close()
            raise
        self.listener = CommandListener(listener)
        self.telemetry = HttpPublisher((LOOPBACK, telemetry_port), STATE_PATH) if telemetry_port else None
        self.fixture_odom = HttpPublisher((LOOPBACK, fixture_port), '/odom') if fixture_port else None
        self.link = self.lease = self.revision = self.fault = self.action_session = None
        self.armed = False
        self.last_goal = 0
        self.run_id = ''
        self.last_clock = 0.
        self.record('listening', host=host, port=port)

    def on_odom(self, message):
        super().on_odom(message)
        if self.fixture_odom is not None and self.odom is not None:
            try:
                heading = yaw(message.pose.pose.orientation)
            except ValueError:
                return
            self.fixture_odom.publish({'robot_id': self.robot, 'x': self.odom['x'],
                                       'y': self.odom['y'], 'yaw': heading})

    def on_map(self, message):
        try:
            if message.header.frame_id != self.config['map_frame']:
                raise ValueError('Unexpected map frame')
            revision = map_revision(occupancy_grid(message), message.header.frame_id)
        except ValueError as error:
            self.disconnect(str(error))
            self.revision = None
            return
        if self.revision != revision:
            if self.link is not None:
                self.disconnect('Map revision changed')
            self.revision = revision
            self.record('map_ready', map_revision=revision, robot=self.robot)

    def on_start(self, request, response):
        now = self.get_clock().now().nanoseconds * 1e-9
        progress = self.lease.progress if self.lease else None
        if (self.fault is not None or self.armed or self.adapter.in_flight or progress is None
                or not self.lease.alive(time.monotonic()) or not 0. <= now - progress['clock'] <= self.max_gap
                or (self.traffic_enabled and not self.adapter.navigation.traffic_fresh(progress['run_id'], now))
                or not self.observation_health(self.adapter.observe(now).get(self.robot), now)):
            response.message = 'Require a fresh unarmed session, healthy localization, traffic readiness and retired prior goal'
            return response
        self.armed = True
        self.record('armed', session=self.run_id)
        response.success, response.message = True, 'Fresh Edge session authorized for motion'
        return response

    def stop_mission(self, reason):
        self.armed = False
        self.adapter.stop(self.robot)
        self.publish_lock(True)
        if self.fault is None:
            self.fault = reason
            self.record('local_stop', session=self.run_id, reason=reason)

    def disconnect(self, reason):
        self.stop_mission(reason)
        if self.link is not None:
            self.link.close()
            self.link = self.lease = None
            self.record('disconnected', session=self.run_id, reason=reason)

    def accept(self, wall):
        if self.link is not None or self.revision is None:
            return
        try:
            conn, _ = self.listener.accept()
        except BlockingIOError:
            return
        self.run_id = uuid.uuid4().hex
        self.link = CommandConnection(conn, self.robot, self.revision, self.run_id)
        self.lease = CommandLease(wall)
        self.armed, self.fault, self.last_goal = False, None, 0
        self.telemetry_sequence = 0
        self.link.send('hello')
        self.record('connected_disarmed', session=self.run_id)

    def handle_frame(self, kind, data, now, wall):
        if kind == 'hello':
            fields(data, '')
        elif kind == 'progress':
            progress = unpack_progress(data)
            if (self.lease.progress is not None and progress['run_id'] != self.lease.progress['run_id']
                    or not set(progress['moving_robots']) <= self.config['robots'].keys()
                    or any(target not in self.config['targets'] or not set(robots) <= self.config['robots'].keys()
                           for target, robots in progress['active'].items())):
                raise LinkError('Wrong mission run or active rescue assignment')
            if progress['clock'] > now:
                raise LinkError('Wrong simulation epoch')
            # A delayed heartbeat cannot unlock motion or extend the lease.
            if now - progress['clock'] <= self.max_gap:
                self.lease.renew(progress, wall)
        elif kind in ('goal', 'backup'):
            frame = self.config['map_frame']
            if kind == 'backup':
                if self.traffic_enabled:
                    raise LinkError('Direct BackUp bypasses fleet path reservations')
                distance = self.config.get('executor', {}).get('departure_distance', .4)
                goal = unpack_backup(data, self.robot, frame, distance)
            else:
                goal = unpack_goal(data, self.robot, frame)
            if (not self.armed or self.fault is not None or not self.lease.alive(wall)
                    or not self.lease.recent(data['seen'], wall)):
                raise LinkError('Goal without current motion authorization')
            if goal.id <= self.last_goal:
                self.record('duplicate_goal_ignored', goal_id=goal.id)
                return
            if self.adapter.pending is not None or (self.adapter.in_flight and not self.adapter.job.cancel_requested):
                raise LinkError('A prior goal must be canceled or terminal before replacement')
            self.last_goal = goal.id
            self.record('command_rx', goal_id=goal.id, session=self.run_id)
            self.adapter.dispatch(goal)
        elif kind == 'cancel':
            fields(data, 'id')
            if not positive_int(data['id']):
                raise LinkError('Invalid cancellation')
            for goal in (self.adapter.pending, self.adapter.goal if self.action_session == self.run_id else None):
                if goal is not None and goal.id == data['id']:
                    self.adapter.cancel(goal)
        elif kind == 'stop':
            fields(data, 'reason')
            if not identifier(data['reason']):
                raise LinkError('Invalid stop reason')
            self.stop_mission(data['reason'])
        else:
            raise LinkError('Unexpected coordinator message')

    def send_state(self, now, wall, observation):
        action = None
        if self.adapter.job is not None and self.action_session == self.run_id:
            job = self.adapter.job
            waiting = self.traffic_enabled and self.lease.progress is not None and self.robot in (
                self.adapter.navigation.traffic_waits(self.lease.progress['run_id'], now))
            action = {'id': self.adapter.goal.id, 'status': job.status,
                      'uuid': bytes(job.handle.goal_id.uuid).hex() if job.handle else None,
                      'distance_remaining': self.adapter.distance_remaining, 'traffic_waiting': waiting}
        state = {'clock': now, 'armed': self.armed, 'fault': self.fault,
                 'observation': pack_observation(observation), 'action': action}
        if self.telemetry is None:
            seq = self.link.send('state', **state)
        else:
            self.telemetry_sequence += 1
            seq = self.telemetry_sequence
            self.telemetry.publish({'version': WIRE_VERSION, 'robot': self.robot, 'map': self.revision,
                                    'session': self.run_id, 'seq': seq, 'produced': wall, 'state': state})
        if self.lease.states and self.lease.states[-1][0] == seq:
            self.lease.states[-1] = (seq, wall)
        else:
            self.lease.states.append((seq, wall))
        self.record('telemetry_tx', session=self.run_id, sequence=seq, produced=wall)

    def tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        wall = time.monotonic()
        observation = self.adapter.observe(now).get(self.robot)
        if observation is not None:
            observation = replace(observation, velocity=self.measured_velocity(observation.stamp))
        healthy = self.observation_health(observation, now)
        try:
            if self.link is not None and now < self.last_clock:
                self.disconnect('Simulation clock moved backwards')
            self.last_clock = now
            self.accept(wall)
            if self.link is not None:
                if not self.lease.alive(wall):
                    raise LinkError('Monotonic command lease expired')
                for kind, data in self.link.poll():
                    self.handle_frame(kind, data, now, wall)
                if self.armed and not healthy:
                    self.stop_mission(f'Missing, stale or invalid robot state: {self.robot}')
                progress = self.lease.progress
                if (self.armed and self.traffic_enabled
                        and not self.adapter.navigation.traffic_fresh(progress['run_id'], now)):
                    self.stop_mission(f'Missing or stale traffic arbiter: {self.robot}')
                # The disarmed handshake sends only HELLO until the peer replies.
                if self.link.received:
                    self.send_state(now, wall, observation)
        except (LinkError, OSError) as error:
            self.disconnect(str(error))

        progress = self.lease.progress if self.lease else None
        allow = bool(self.armed and healthy and progress and self.robot in progress['moving_robots']
                     and 0. <= now - progress['clock'] <= self.max_gap)
        if allow and self.adapter.pending is not None and not self.adapter.in_flight:
            self.action_session = self.run_id
        self.adapter.advance(allow)
        locked = not (allow and self.adapter.can_move)
        self.publish_lock(locked)
        state = (progress['state'] if progress else 'WAITING_FOR_PLAN') if self.fault is None else 'STOPPED'
        if self.publish_fleet_progress:
            active = progress['active'] if self.armed and progress else {}
            self.publish_ros_progress({'time': progress['clock'] if progress else 0.,
                                       'run_id': progress['run_id'] if progress else self.run_id,
                                       'state': state, 'localized': {self.robot: healthy}, 'motion_locked': locked,
                                       'moving_robots': progress['moving_robots'] if self.armed and progress else []}, active)
        self.record_observation(state, observation, healthy, locked)

    def destroy_node(self):
        if self.link is not None:
            self.link.close()
            self.link.join()
        self.listener.close()
        for publisher in (self.telemetry, self.fixture_odom):
            if publisher is not None:
                publisher.close()
        return super().destroy_node()


def main(args=None):
    run_ros_node(GazeboBridgeNode, args)
