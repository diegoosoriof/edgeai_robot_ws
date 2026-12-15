"""Verify the hardware action and command gate without a ROS graph or a network."""

import time
from concurrent.futures import Future
from types import SimpleNamespace
from unittest.mock import Mock

from action_msgs.msg import GoalStatus

from edgeai_aruco.part1_hardware import cmd_vel_gain
from edgeai_rescue.geometry import OccupancyGrid
from edgeai_rescue.part2_agent import (
    LEASE, Part2Agent, ReservedGoals, map_matches, stamp_ns, valid_twist,
)
from edgeai_rescue.reservation_clearance import decode_clearance
from edgeai_rescue.ros_support import pose_message
from edgeai_rescue.traffic import Standstill

from geometry_msgs.msg import Twist

from nav_msgs.msg import OccupancyGrid as GridMessage, Odometry, Path

import numpy as np

import pytest

from rclpy.time import Time


GOAL = {'id': 1797062000123456789, 'target_id': 'S1', 'pose': [2., 2., .1]}
ROUTE = GOAL['id'] + 100


def reply(goal=GOAL, permit=None, mode='RUN'):
    """Create an authenticated reply from the Edge link."""
    return {'mode': mode, 'goal': goal, 'permit': permit, 'traffic': 'test'}


def route(route_id=ROUTE, goal=GOAL):
    """Use the goal and path stamp convention implemented by reserved_navigation.cpp."""
    message = Path()
    message.header.frame_id = 'map'
    message.header.stamp = Time(nanoseconds=route_id).to_msg()
    for x in [1., 1.5, 2.]:
        message.poses.append(pose_message([x, 2., 0.], Time(nanoseconds=goal['id']).to_msg()))
    return message


@pytest.fixture
def goals():
    """Simulate both asynchronous Nav2 futures with explicit completion in each test."""
    client = Mock()
    client.send_goal_async.return_value = Future()
    grid = OccupancyGrid(np.zeros((40, 40)), .1)
    return ReservedGoals(Mock(), 'robot1', client, '/trees/reserved_navigation.xml', grid)


def accept(goals):
    """Accept the outstanding request and advertise its first route."""
    handle = Mock(accepted=True)
    handle.get_result_async.return_value = Future()
    goals.client.send_goal_async.return_value.set_result(handle)
    goals.on_path(route())
    return handle


def grant(route_id=ROUTE, first_pose=1, granted=True):
    """Return one grant or denial for a particular path and cursor."""
    return reply(permit={'route_id': route_id, 'first_pose': first_pose, 'granted': granted})


def test_permits_are_bound_to_live_routes_and_cursor(goals):
    """Require a grant after a replan and reject conflicting paths under a retained ID."""
    goals.apply(reply(None, mode='WAIT'), 0., .1, False)
    assert goals.state() == {'goal_id': None, 'status': 'IDLE', 'route': None}
    goals.apply(reply(), .1, .2, True)
    request = goals.client.send_goal_async.call_args.args[0]
    assert request.behavior_tree == '/trees/reserved_navigation.xml'
    assert stamp_ns(request.pose.header) == GOAL['id']
    assert request.pose.header.frame_id == 'map' and request.pose.pose.position.x == 2.
    assert goals.state()['status'] == 'PENDING' and not goals.granted
    accept(goals)
    assert goals.state()['status'] == 'ACTIVE' and not goals.granted
    goals.apply(grant(), .2, .3, True)
    assert goals.granted and list(goals.permission.publish.call_args.args[0].data) == [ROUTE, 1]
    goals.on_path(route())
    assert goals.granted
    goals.apply(grant(granted=False), .3, .4, True)
    assert not goals.granted and list(goals.permission.publish.call_args.args[0].data) == [-ROUTE, 1]
    goals.apply(grant(), .4, .5, True)
    goals.on_path(route(ROUTE + 1))
    assert not goals.granted
    goals.apply(grant(), .5, .6, True)
    assert not goals.granted
    goals.apply(grant(ROUTE + 1), .6, .7, True)
    assert goals.granted
    malformed = route(ROUTE + 1)
    malformed.poses[-1].pose.position.x = 1.9
    with pytest.raises(ValueError, match='Conflicting'):
        goals.on_path(malformed)
    goals.on_path(route(goal={**GOAL, 'id': GOAL['id']-1}))
    assert not goals.granted and not goals.state()['route']
    with pytest.raises(ValueError, match='replayed'):
        goals.on_path(route(ROUTE + 1))
    goals.client.send_goal_async.assert_called_once()


def test_withdrawal_before_acceptance_cancels_eventual_handle(goals):
    """A late acknowledgment must never revive a canceled dispatch."""
    goals.apply(reply(), 0., .1, True)
    goals.apply(reply(None), .1, .2, True)
    handle = accept(goals)
    assert not goals.active and goals.state()['route'] is None
    handle.cancel_goal_async.assert_called_once()
    handle.get_result_async.return_value.set_result(SimpleNamespace(result=None, status=GoalStatus.STATUS_CANCELED))
    assert goals.state()['status'] == 'CANCELED'
    goals.apply(reply(None), .2, .3, True)
    assert goals.state()['status'] == 'IDLE'
    with pytest.raises(ValueError, match='replayed'):
        goals.apply(reply(), .3, .4, True)


def test_success_does_not_dispatch_twice_or_authorize_motion(goals):
    """Keep terminal acknowledgment visible until the assigned task is retired."""
    goals.apply(reply(), 0., .1, True)
    handle = accept(goals)
    handle.get_result_async.return_value.set_result(SimpleNamespace(result=None, status=GoalStatus.STATUS_SUCCEEDED))
    goals.apply(grant(), .1, .2, True)
    assert not goals.granted and goals.state()['status'] == 'SUCCEEDED'
    assert goals.state()['route'] is None
    goals.client.send_goal_async.assert_called_once()
    goals.apply(reply(None), .2, .3, True)
    assert goals.state()['status'] == 'IDLE'


@pytest.mark.parametrize('bad', [
    {'pose': [20., 2., 0.]}, {'pose': [float('nan'), 0., 0.]}, {'id': -1}, {'id': True}, {'id': 2**63},
])
def test_bad_commands_do_not_reach_nav2(goals, bad):
    """Reject invalid or out-of-map goals."""
    with pytest.raises(ValueError):
        goals.apply(reply({**GOAL, **bad}), 0., .1, True)
    goals.client.send_goal_async.assert_not_called()


def test_unready_expired_and_overlapping_commands(goals):
    """Reject fresh responses after expiration as well as late responses to an old sample."""
    with pytest.raises(RuntimeError):
        goals.apply(reply(), 0., .1, False)
    with pytest.raises(RuntimeError):
        goals.apply(reply(), 0., LEASE, True)
    goals.apply(reply(), 0., .1, True)
    accept(goals)
    with pytest.raises(ValueError):
        goals.apply(grant(first_pose=3), .1, .2, True)
    with pytest.raises(ValueError):
        goals.apply(reply({**GOAL, 'id': GOAL['id']+1}), .2, .3, True)
    with pytest.raises(RuntimeError):
        goals.apply(grant(), .8, .9, True)
    with pytest.raises(RuntimeError, match='stopped'):
        goals.apply(reply(None, mode='STOP'), .3, .4, True)


@pytest.mark.parametrize('gain', [1., 10.])
def test_velocity_gate_checks_freshness_limits_and_permission(goals, gain):
    """Forward only new, bounded collision-monitor outputs during a grant."""
    now = time.monotonic()
    stamp = GOAL['id']
    fake = SimpleNamespace(goals=goals, fault=None, unlocked_ns=stamp, vel=Mock(), cmd_vel_gain=gain,
                           estimate=Mock(return_value=[1., 1., 0.]), stop=Mock(),
                           get_clock=lambda: SimpleNamespace(now=lambda: Time(nanoseconds=stamp + 100)))
    cmd = Twist()
    cmd.linear.x = .18
    cmd.angular.z = -.55

    def send(source=stamp):
        Part2Agent.on_velocity(fake, cmd, {'source_timestamp': source})
        return fake.vel.publish.call_args.args[0].linear.x

    goals.apply(reply(), now, now, True)
    accept(goals)
    assert send() == 0.
    goals.apply(grant(), now, now, True)
    assert send() * gain == pytest.approx(.18)
    assert fake.vel.publish.call_args.args[0].angular.z * gain == pytest.approx(-.55)
    assert (cmd.linear.x, cmd.angular.z) == (.18, -.55)
    cmd.linear.x = -.15
    assert send() * gain == pytest.approx(-.15)
    assert send(stamp - 1) == 0.
    assert send(stamp + 101) == 0.
    fake.estimate.return_value = None
    assert send() == 0.
    fake.estimate.return_value = [1., 1., 0.]
    cmd.angular.z = .61
    assert not valid_twist(cmd)
    send()
    fake.stop.assert_called_once()
    goals.deadline = 0.
    assert send() == 0.


def test_driver_gain_defaults_to_bundled_adapter_and_rejects_unknown_gains(monkeypatch):
    monkeypatch.delenv('EDGEAI_CMD_VEL_GAIN', raising=False)
    assert cmd_vel_gain() == 10.
    monkeypatch.setenv('EDGEAI_CMD_VEL_GAIN', '1')
    assert cmd_vel_gain() == 1.
    for invalid in ('', '0', '0.1', '-1', 'nan', '100'):
        monkeypatch.setenv('EDGEAI_CMD_VEL_GAIN', invalid)
        with pytest.raises(ValueError, match='EDGEAI_CMD_VEL_GAIN'):
            cmd_vel_gain()


def test_live_map_must_match_submission():
    """Check all trinary cells, geometry and frame even when robot and run IDs match."""
    grid = OccupancyGrid(np.array([[0, -1], [100, 0]]), .05)
    msg = GridMessage()
    msg.header.frame_id = 'map'
    msg.info.width = msg.info.height = 2
    msg.info.resolution = .05
    msg.info.origin.orientation.w = 1.
    msg.data = [0, -1, 100, 0]
    assert map_matches(msg, grid)
    msg.data[1] = 0
    assert not map_matches(msg, grid)
    msg.data[1] = -1
    msg.info.origin.position.x = .1
    assert not map_matches(msg, grid)


@pytest.mark.parametrize('lost', ['lease', 'localization', 'ssh'])
def test_local_fault_cancels_and_zeroes_even_during_an_outstanding_request(goals, lost):
    """Stop without waiting for the worker and never accept a reply from the retired lease."""
    now = time.monotonic()
    goals.apply(reply(), now, now, True)
    handle = accept(goals)
    goals.apply(grant(), now, now, True)
    fake = SimpleNamespace(goals=goals, fault=None, unlocked_ns=GOAL['id'], vel=Mock(),
                           estimate=Mock(return_value=[1., 1., 0.]), waiting_for='', previous_reason='',
                           motion=Mock(duration=Mock(return_value=1.)), still=Mock(), outstanding=True,
                           responses=Mock(get_nowait=Mock(return_value=(now, RuntimeError('SSH disconnected')))),
                           get_clock=lambda: SimpleNamespace(now=lambda: Time(nanoseconds=GOAL['id'])),
                           get_logger=Mock())
    fake.stop = lambda reason: Part2Agent.stop(fake, reason)
    fake.lock = lambda: Part2Agent.lock(fake)
    if lost == 'lease':
        goals.deadline = 0.
    if lost == 'localization':
        fake.estimate.return_value = None
        fake.waiting_for = 'AMCL'
    Part2Agent.tick(fake)
    assert fake.fault and not goals.granted and not goals.active
    assert fake.vel.publish.call_args.args[0] == Twist()
    handle.cancel_goal_async.assert_called_once()
    Part2Agent.tick(fake)
    assert fake.responses.get_nowait.call_count == int(lost == 'ssh')
    handle.cancel_goal_async.assert_called_once()


def test_stale_odom_and_hidden_motion_reset_standstill():
    """Capture brief movement between exchanges and forward only valid odometry to Nav2."""
    now = GOAL['id']
    fake = SimpleNamespace(odom=None, motion=Standstill(), nav_odom=Mock(), odom_frame='odom',
                           get_clock=lambda: SimpleNamespace(now=lambda: Time(nanoseconds=now)))
    msg = Odometry()
    msg.header.frame_id = 'odom'
    msg.pose.pose.orientation.w = 1.

    def observe(delta, linear):
        msg.header.stamp = Time(nanoseconds=now + delta).to_msg()
        msg.twist.twist.linear.x = linear
        Part2Agent.on_odom(fake, msg)
        return fake.motion.duration(now / 1e9)

    assert observe(-300_000_000, 0.) == 0.
    assert observe(-100_000_000, 0.) == pytest.approx(.2)
    assert observe(-90_000_000, -.1) == -1.
    assert observe(-80_000_000, 0.) == 0.
    assert observe(-200_000_000, 0.) == -1.
    assert observe(-400_000_000, 0.) == -1.
    msg.header.frame_id = 'map'
    assert observe(0, 0.) == -1.
    assert fake.odom is None and fake.nav_odom.publish.call_count == 4


def test_telemetry_optionally_attaches_fresh_costmap_clearance(goals):
    """Keep normal reservations running if priority-swap evidence is missing."""
    now = GOAL['id']
    pose = [1., 1., 0.]
    fake = SimpleNamespace(odom=(now, 0., 0.), goals=goals, costmap=None)
    sample = Part2Agent.telemetry(fake, now, pose, 1.)
    assert sample['ready'] and sample['clearance'] is None
    costmap = fake.costmap = GridMessage()
    costmap.header.frame_id = 'map'
    costmap.header.stamp = Time(nanoseconds=now).to_msg()
    costmap.info.width = costmap.info.height = 80
    costmap.info.resolution = .05
    costmap.info.origin.orientation.w = 1.
    costmap.data = [0] * 6400
    costmap.data[25*80+20] = 100
    packet = Part2Agent.telemetry(fake, now, pose, 1.)['clearance']
    grid = decode_clearance(packet, pose, now)
    assert grid is not None and np.count_nonzero(grid.data == 100) == 1
    assert Part2Agent.telemetry(fake, now, None, -1.)['clearance'] is None
    sample = Part2Agent.telemetry(fake, now + 2_000_000_000, pose, 1.)
    assert sample['ready'] and sample['clearance'] is None
