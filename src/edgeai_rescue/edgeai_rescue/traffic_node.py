"""Part 2 reservation arbitration and RViz display."""
import json
import math

import numpy as np
import rclpy
from geometry_msgs.msg import Point, Twist
from nav_msgs.msg import OccupancyGrid as GridMessage, Odometry, Path
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool, Float64, Int64MultiArray, String
from visualization_msgs.msg import Marker, MarkerArray

from .geometry import OccupancyGrid, shift_pose
from .ros_support import JsonEvidence, LATCHED, load_config, seconds, steady_timer, yaw
from .traffic import DirectedPath, Reservations, Standstill


class TrafficNode(Node):
    def __init__(self):
        super().__init__('rescue_traffic')
        config = load_config(self)
        self.names = list(config['robots'])
        self.offset = self.declare_parameter('control_offset_x', 0.).value
        footprint = self.declare_parameter('footprint', [-.23, -.17, .20, -.17, .20, .17, -.23, .17]).value
        self.policy = Reservations(self.names, config.get('traffic', {}), np.reshape(footprint, (-1, 2)), self.offset)
        self.evidence = JsonEvidence(self.declare_parameter('evidence_dir', 'rescue_evidence').value,
                                     'traffic_events.jsonl')
        self.verification, self.progress, self.paths, self.maps = {}, {}, {}, {}
        self.motion = {name: Standstill() for name in self.names}
        self.stationary = {}
        self.run_id = None
        self.last_tick = -1.
        self.last_draw = None
        self.last_states, self.last_swaps = {}, []
        self.permissions, self.locks, self.stops = {}, {}, {}
        self.create_subscription(String, '/rescue/verification',
                                 lambda msg: setattr(self, 'verification', json.loads(msg.data)), LATCHED)
        self.create_subscription(String, '/rescue/progress', self.on_progress, LATCHED)
        self.markers = self.create_publisher(MarkerArray, '/rescue/traffic_markers', LATCHED)
        self.regions = self.create_publisher(MarkerArray, '/rescue/reservation_rectangles', LATCHED)
        self.region_counts = {}
        self.status = self.create_publisher(String, '/rescue/traffic', LATCHED)
        for name in self.names:
            self.create_subscription(Odometry, f'/{name}/odom', lambda m, r=name: self.on_odom(r, m),
                                     qos_profile_sensor_data)
            self.stationary[name] = self.create_publisher(Float64, f'/{name}/traffic_stopped_seconds', 1)
            self.create_subscription(Path, f'/{name}/traffic_path', lambda m, r=name: self.on_path(r, m), LATCHED)
            self.create_subscription(GridMessage, f'/{name}/global_costmap/costmap',
                                     lambda m, r=name: self.on_map(r, m), LATCHED)
            self.permissions[name] = self.create_publisher(Int64MultiArray, f'/{name}/traffic_permission', 1)
            self.locks[name] = self.create_publisher(Bool, f'/{name}/traffic_stop', 1)
            self.stops[name] = self.create_publisher(Twist, f'/{name}/mux_cmd_vel', 1)
        self.timer = steady_timer(self, .1, self.tick)

    def on_progress(self, msg):
        self.progress = json.loads(msg.data)
        if self.progress['run_id'] != self.run_id:
            self.policy.reset()
            self.motion = {name: Standstill() for name in self.names}
            self.paths.clear()
            self.last_states, self.last_swaps = {}, []
            self.run_id = self.progress['run_id']

    def on_odom(self, name, msg):
        pose, twist = msg.pose.pose, msg.twist.twist
        try:
            heading = yaw(pose.orientation)
        except ValueError:
            heading = math.nan
        self.motion[name].observe(seconds(msg.header.stamp), (pose.position.x, pose.position.y, heading),
                                  math.hypot(twist.linear.x, twist.linear.y), twist.angular.z)

    def on_path(self, name, msg):
        if not msg.poses:
            self.paths.pop(name, None)
            return
        stamp = msg.header.stamp
        route_id = stamp.sec * 1_000_000_000 + stamp.nanosec
        if name in self.paths and self.paths[name][0] == route_id:
            return  # Re-advertisement of the same route retains progress at cusps.
        points = np.array([(p.pose.position.x, p.pose.position.y) for p in msg.poses])
        try:
            if msg.header.frame_id != 'map' or not np.isfinite(points).all():
                raise ValueError('invalid map-frame position')
            headings = np.array([yaw(p.pose.orientation) for p in msg.poses])
        except ValueError as error:
            self.paths.pop(name, None)
            self.get_logger().error(f'{name} submitted an invalid traffic path: {error}')
            return
        self.paths[name] = route_id, DirectedPath(points, headings)

    def on_map(self, name, msg):
        if msg.header.frame_id != 'map':
            return
        origin = msg.info.origin
        # Nav2 encodes lethal obstacles as 100 and their inscribed inflation
        # band as 99. We test the entire padded footprint against these cells;
        # treating the band as solid would add robot clearance a second time.
        grid = OccupancyGrid(np.asarray(msg.data).reshape(msg.info.height, msg.info.width), msg.info.resolution,
                             (origin.position.x, origin.position.y, yaw(origin.orientation)), blocked_at=100)
        self.maps[name] = seconds(msg.header.stamp), grid

    def swap_clear(self, name, polygons):
        if name not in self.maps:
            return False
        stamp, grid = self.maps[name]
        if not 0 <= self.last_tick - stamp <= 1.5:
            return False
        # The costmap contains lidar, live peer observations, and static obstacles.
        return all(grid.polygon_is_free(polygon) for polygon in polygons)

    def tick(self):
        now = self.get_clock().now().nanoseconds*1e-9
        if now < self.last_tick:
            self.paths.clear()
            self.policy.reset()
        healthy = (bool(self.run_id) and self.verification.get('run_id') == self.run_id
                   and all(0 <= now-data.get('time', -1e6) < .5 for data in (self.progress, self.verification))
                   and all(self.verification.get('localized', {}).get(r) for r in self.names))
        poses = {r: shift_pose([p['x'], p['y'], p['yaw']], self.offset)
                 for r, p in self.verification.get('poses', {}).items() if r in self.names}
        healthy = healthy and len(poses) == len(self.names)
        moving = self.progress.get('moving_robots', [])
        rows, reverse = {}, {}
        for r, (_, path) in self.paths.items():
            if healthy and r in moving:
                rows[r], reverse[r] = path.clip(poses[r][:2], self.policy.horizon)
        self.last_tick = now
        stopped = {r: motion.duration(now) if healthy else -1. for r, motion in self.motion.items()}
        self.policy.update(now, rows, poses, self.swap_clear, stopped, reverse)
        states = {}
        for name in self.names:
            self.stationary[name].publish(Float64(data=stopped[name]))
            d = self.policy.decisions.get(name)
            state = d.state if healthy and d else 'unlocalized'
            wait = bool(name in rows and d and d.waiting)
            locked = not healthy or wait
            self.locks[name].publish(Bool(data=locked))
            if locked:
                self.stops[name].publish(Twist())
            if name in self.paths:
                permit = name in rows and not locked and state == 'moving'
                route_id, path = self.paths[name]
                # Send the route ID and its cursor atomically so a grant
                # cannot resume another route or reuse an earlier cursor.
                self.permissions[name].publish(Int64MultiArray(
                    data=[route_id if permit else -route_id, path.first_pose_index]))
            states[name] = {'rank': self.policy.ranks.index(name)+1, 'state': state,
                            'blocker': d.blocker if healthy and d else ''}
        event = {'time': now, 'run_id': self.run_id, 'robots': states, 'swaps': list(self.policy.swaps),
                 'stationary_seconds': stopped, 'granted_boxes': {r: len(b) for r, b in self.policy.rectangles.items()}}
        self.status.publish(String(data=json.dumps(event)))
        if states != self.last_states or self.policy.swaps != self.last_swaps:
            self.evidence.write(event)
            self.last_states, self.last_swaps = states, list(self.policy.swaps)
        if self.last_draw is None or now < self.last_draw or now - self.last_draw >= .25:
            self.last_draw = now
            if self.markers.get_subscription_count():
                self.draw(poses, self.policy.granted_rows, states)
            if self.regions.get_subscription_count():
                self.draw_rectangles(poses, states)

    def draw_rectangles(self, poses, states):
        markers = MarkerArray()
        for name, state in states.items():
            boxes = self.policy.rectangles.get(name, ())
            color = (.05, .72, .18) if state['state'] == 'moving' else (.95, .38, .04)
            for i, vertices in enumerate(boxes):
                outline = Marker(ns=name, id=i, type=Marker.LINE_STRIP)
                outline.header.frame_id = 'map'
                outline.pose.orientation.w = 1.
                outline.scale.x = .012
                outline.color.r, outline.color.g, outline.color.b = color
                outline.lifetime.nanosec = 800_000_000
                outline.color.a = .8
                points = [Point(x=x, y=y, z=.045) for x, y in vertices]
                outline.points = [*points, points[0]]
                markers.markers.append(outline)
            for i in range(len(boxes), self.region_counts.get(name, 0)):
                remove = Marker(ns=name, id=i, action=Marker.DELETE)
                remove.header.frame_id = 'map'
                markers.markers.append(remove)
            # Repeat deletes for retired IDs: a slow RViz subscriber may skip
            # the first snapshot that shortened a chain.
            self.region_counts[name] = max(len(boxes), self.region_counts.get(name, 0))
            # Show the physical footprint separately from the padded reservations.
            body = Marker(ns=f'{name}/footprint', id=0, type=Marker.LINE_STRIP)
            body.header.frame_id = 'map'
            if name in poses and state['state'] in ('yielding', 'blocked', 'clearing'):
                x, y, angle = poses[name]
                body.pose.position = Point(x=x, y=y, z=.065)
                body.pose.orientation.z, body.pose.orientation.w = math.sin(angle/2), math.cos(angle/2)
                body.scale.x = .024
                body.color.r, body.color.g, body.color.b, body.color.a = .83, .20, .04, 1.
                points = [Point(x=px, y=py) for px, py in self.policy.body]
                body.points = [*points, points[0]]
                body.lifetime.nanosec = 800_000_000
            else:
                body.action = Marker.DELETE
            markers.markers.append(body)
        self.regions.publish(markers)

    def draw(self, poses, rows, states):
        markers = MarkerArray()
        for name, state in states.items():
            color = (.15, .95, .3) if state['state'] == 'moving' else (1., .55, .1)
            route = Marker(ns=name, id=0, type=Marker.LINE_STRIP)
            route.header.frame_id = 'map'
            route.pose.orientation.w = 1.
            route.scale.x = .065
            route.color.r, route.color.g, route.color.b, route.color.a = *color, .85
            if state['state'] == 'moving' and len(rows.get(name, ())) >= 2:
                route.points = [Point(x=x, y=y, z=.065) for x, y in rows[name]]
            else:
                route.action = Marker.DELETE
            label = Marker(ns=name, id=1, type=Marker.TEXT_VIEW_FACING)
            label.header.frame_id = 'map'
            label.pose.orientation.w = 1.
            label.scale.z = .13
            label.color = route.color
            if name in poses:
                label.pose.position = Point(x=poses[name][0], y=poses[name][1], z=.45)
                label.text = f"{name}#{state['rank']}"
                if state['blocker']:
                    label.text += f"\n{state['state']}: {state['blocker']}"
            else:
                label.action = Marker.DELETE
            markers.markers.extend([route, label])
        self.markers.publish(markers)


def main(args=None):
    rclpy.init(args=args)
    node = TrafficNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.evidence.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
