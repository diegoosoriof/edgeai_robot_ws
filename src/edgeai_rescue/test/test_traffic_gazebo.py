"""Opt-in end-to-end checks; each case uses an isolated localhost ROS domain."""
import itertools
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

import pytest
import yaml

pytestmark = pytest.mark.skipif(os.environ.get('EDGEAI_TRAFFIC_GAZEBO_TEST') != '1',
                                reason='set EDGEAI_TRAFFIC_GAZEBO_TEST=1 to run Gazebo')


@pytest.mark.parametrize('count', [4, 2])
def test_rescue_mission_from_start_row(count, tmp_path, monkeypatch):
    run_rescue(count, tmp_path, monkeypatch)


def test_blue_crosses_the_reported_gap(tmp_path, monkeypatch):
    run_rescue(2, tmp_path, monkeypatch, passage=True)


def run_rescue(count, tmp_path, monkeypatch, passage=False):
    import rclpy
    import numpy as np
    from edgeai_rescue.traffic import corridors_overlap
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.parameter import Parameter
    from visualization_msgs.msg import Marker, MarkerArray
    from std_msgs.msg import String
    from edgeai_rescue.geometry import Pose2D, polygon_at, polygons_overlap
    from edgeai_rescue.robot_model import describe_robot
    from edgeai_rescue.ros_support import LATCHED, seconds, yaw

    workspace = Path(__file__).resolve().parents[3]
    urdf = workspace/'src/edgeai_robot_description/urdf/edgeai_robot_real.urdf.xacro'
    _, footprint = describe_robot(urdf, 'robot1')
    monkeypatch.setenv('ROS_DOMAIN_ID', str(int(os.environ.get('EDGEAI_TEST_DOMAIN_BASE', '90')) + (5 if passage else count)))
    names = [f'robot{i+1}' for i in range(count)]
    starts = {n: {'x': .45 + .65*i, 'y': .50, 'yaw': math.pi/2} for i, n in enumerate(names)}
    config_args = []
    if passage:
        # Blue's measured map->base_footprint when Smac reported "Start occupied".
        starts['robot1'] = {'x': 1.656, 'y': 2.785, 'yaw': .055}
        config = yaml.safe_load((workspace/'src/edgeai_rescue/config/mission.yaml').read_text())
        config['robots'] = starts
        case = tmp_path/'passage.yaml'
        case.write_text(yaml.safe_dump(config))
        config_args.append(f'config_file:={case}')
    passage_trace = []
    mission, initial_poses, left_start = {}, {}, {}
    pose_samples, collision = 0, None
    driven, verified, drawn = set(), set(), set()
    marker_sizes, region_robots, max_rectangles = [], set(), 0
    commands = {name: [] for name in names}
    odometry = {name: [] for name in names}
    traffic = {name: [] for name in names}

    def status(msg):
        report = json.loads(msg.data)
        for name, robot in report['robots'].items():
            traffic[name].append((report['time'], robot['state'] in ('yielding', 'blocked', 'clearing')))

    def motion(name, msg):
        pose = msg.pose.pose
        odometry[name].append((seconds(msg.header.stamp), pose.position.x, pose.position.y, yaw(pose.orientation)))

    def rectangles(msg):
        nonlocal max_rectangles
        grants = {}
        for m in msg.markers:
            if m.ns in names and m.action == Marker.ADD:
                assert m.type == Marker.LINE_STRIP and len(m.points) == 5 and m.points[0] == m.points[-1]
                grants.setdefault(m.ns, []).append(np.array([(p.x, p.y) for p in m.points[:-1]]))
        region_robots.update(grants)
        for boxes in grants.values():
            max_rectangles = max(max_rectangles, len(boxes))
        for a, b in itertools.combinations(grants, 2):
            assert not corridors_overlap(grants[a], grants[b]), ('published grants overlap', a, b)

    def velocity(name, cmd):
        commands[name].append((node.get_clock().now().nanoseconds*1e-9, cmd.linear.x, cmd.angular.z))
        if abs(cmd.linear.x) > .05:
            driven.add(name)

    def poses(msg):
        nonlocal pose_samples, collision
        report = json.loads(msg.data)
        robots = report['poses']
        verified.update(name for name, check in report['targets'].items() if check['completed'])
        if set(robots) == set(names) and all(report['localized'].values()):
            if passage:
                passage_trace.append((robots['robot1']['x'], robots['robot1']['y']))
            if not initial_poses:
                initial_poses.update(robots)
            for name in ('robot1', 'robot2'):
                start, current = initial_poses[name], robots[name]
                if math.hypot(current['x']-start['x'], current['y']-start['y']) >= .8:
                    left_start.setdefault(name, report['time'])
            pose_samples += 1
            bodies = [polygon_at(Pose2D(p['x'], p['y'], p['yaw']), footprint) for p in robots.values()]
            if any(polygons_overlap(a, b) for a, b in itertools.combinations(bodies, 2)):
                collision = robots

    def markers(msg):
        for marker in msg.markers:
            if marker.action != Marker.DELETE and marker.type != Marker.TEXT_VIEW_FACING:
                marker_sizes.append((marker.type, len(marker.points)))
                drawn.add(marker.ns)

    rclpy.init()
    node = rclpy.create_node('rescue_mission_observer', parameter_overrides=[Parameter('use_sim_time', value=True)])
    node.create_subscription(MarkerArray, '/rescue/reservation_rectangles', rectangles, LATCHED)
    node.create_subscription(String, '/rescue/traffic', status, LATCHED)
    node.create_subscription(MarkerArray, '/rescue/traffic_markers', markers, LATCHED)
    node.create_subscription(String, '/rescue/verification', poses, LATCHED)
    node.create_subscription(String, '/rescue/progress', lambda msg: mission.update(json.loads(msg.data)), LATCHED)
    for name in names:
        node.create_subscription(Odometry, f'/{name}/odom', lambda m, r=name: motion(r, m), 20)
        node.create_subscription(Twist, f'/{name}/cmd_vel', lambda m, r=name: velocity(r, m), 20)
    log = tmp_path/'launch.log'
    with log.open('w') as stream:
        fleet_args = [] if count == 4 else [f'num_robots:={count}']
        view_args = [] if os.environ.get('EDGEAI_TEST_RVIZ') == '1' else ['enable_rviz:=false']
        process = subprocess.Popen([str(workspace/'start_part2.sh'), *fleet_args, *view_args, *config_args,
                                    f'evidence_dir:={tmp_path}'], stdout=stream, stderr=subprocess.STDOUT,
                                   start_new_session=True)
        try:
            deadline = time.monotonic() + 300
            while time.monotonic() < deadline and process.poll() is None:
                rclpy.spin_once(node, timeout_sec=.1)
                if mission.get('state') in ('COMPLETED', 'MISSION_COMPLETED', 'FAILED'):
                    break
            assert mission.get('state') in ('COMPLETED', 'MISSION_COMPLETED'), (mission, log)
            assert verified == {'S1', 'C1'} and pose_samples and collision is None, (mission, collision)
            assert set(left_start) == {'robot1', 'robot2'}, ('pair stuck at start', left_start, log)
            config_path, = tmp_path.glob('run_*/mission_config.yaml')
            tuning = yaml.safe_load(config_path.read_text())['traffic']
            from edgeai_rescue.traffic import Reservations
            from edgeai_rescue.robot_model import drive_center_x
            policy = Reservations(names, tuning, footprint, drive_center_x(urdf))
            assert 1 < max_rectangles <= 1 + math.ceil(policy.horizon / policy.spacing - 1e-9)
            prior_swaps = set()
            for line in (config_path.parent/'traffic_events.jsonl').read_text().splitlines():
                event = json.loads(line)
                swaps = set(map(tuple, event['swaps']))
                for a, b in swaps - prior_swaps:
                    assert min(event['stationary_seconds'][n] for n in (a, b)) >= min(
                        tuning['body_swap_seconds'], tuning['stall_seconds'])
                prior_swaps = swaps
            assert len(driven) >= 2 and driven <= drawn and driven <= region_robots
            for name in names:
                for waiting, reports in itertools.groupby(traffic[name], key=lambda sample: sample[1]):
                    stamps = [stamp for stamp, _ in reports]
                    if not waiting or stamps[-1] - stamps[0] < .6:
                        continue
                    # Discard braking and message-delivery transients at the ends.
                    start, end = stamps[0] + .20, stamps[-1] - .10
                    velocities = [(v, w) for t, v, w in commands[name] if start <= t <= end]
                    # The collision monitor may suppress repeat zeros. Its last
                    # command (zero at startup) still applies in a silent interval.
                    previous = next(((v, w) for t, v, w in reversed(commands[name]) if t <= start), (0., 0.))
                    assert all(v == w == 0. for v, w in [previous, *velocities]), (name, previous, velocities)
                    poses_in_wait = [(x, y, a) for t, x, y, a in odometry[name] if start <= t <= end]
                    assert len(poses_in_wait) >= 2, (name, start, end)
                    x0, y0, a0 = poses_in_wait[0]
                    for x, y, a in poses_in_wait:
                        assert math.dist((x, y), (x0, y0)) < .01, (name, start, end)
                        assert abs(math.remainder(a - a0, 2*math.pi)) < math.radians(2), (name, start, end)
            assert 'Running spin' not in log.read_text()
            assert marker_sizes and all(kind == Marker.LINE_STRIP and size >= 1
                                        for kind, size in marker_sizes)
            for name, start in starts.items():
                pose = initial_poses[name]
                assert math.dist((pose['x'], pose['y']), (start['x'], start['y'])) < .12
                assert abs(math.remainder(pose['yaw'] - start['yaw'], math.tau)) < .20
            if passage:
                # Require a direct eastbound crossing between W1 and O2, not a detour.
                inside = list(itertools.takewhile(lambda xy: xy[0] <= 2.22, passage_trace))
                assert len(inside) < len(passage_trace) and any(x >= 2.10 for x, _ in inside)
                assert all(1.40 < x and 2.50 < y < 3.05 for x, y in inside)
        finally:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=20)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGTERM)
                process.wait(timeout=10)
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
    # The simulator and its bridges belong to the launch process group. A
    # surviving server continues simulating after RViz closes and slows reruns.
    try:
        os.killpg(process.pid, 0)
    except ProcessLookupError:
        return
    os.killpg(process.pid, signal.SIGTERM)
    pytest.fail(f'Rescue launch left processes running in group {process.pid}')
