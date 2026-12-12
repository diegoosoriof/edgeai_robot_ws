"""Midterm distance and simultaneous, continuous simulation-time hold rules."""

from pathlib import Path

import pytest

from edgeai_rescue.configuration import load_mission_config
from edgeai_rescue.geometry import Pose2D
from edgeai_rescue.verification import ContinuousHold, LocalizedPose, MeasuredVelocity, RescueVerifier


PACKAGE = Path(__file__).resolve().parents[1]
CONFIG = load_mission_config(PACKAGE / 'config/mission.yaml',
                             PACKAGE.parent / 'edgeai_robot_description')


def observation(x, y, time):
    return LocalizedPose(Pose2D(x, y), time, time, time, .001, .001)


def sample(verifier, time, positions):
    return verifier.sample(time, {robot: observation(*point, time)
                                  for robot, point in positions.items()})


def test_s1_requires_ten_seconds_and_resets_on_leaving_the_radius():
    verifier = RescueVerifier(CONFIG)
    verifier.activate('S1')
    positions = {'robot2': (1.4, 4.1)}
    for tick in range(20, 39):
        result = sample(verifier, tick / 2, positions)
    assert not result['targets']['S1']['completed']
    assert result['targets']['S1']['held_seconds'] == 9.
    # One sample outside the radius invalidates the entire unfinished hold.
    result = sample(verifier, 19.5, {'robot2': (1.501, 4.1)})
    assert result['targets']['S1']['held_seconds'] == 0.
    for tick in range(40, 60):
        result = sample(verifier, tick / 2, positions)
    assert not result['targets']['S1']['completed']
    result = sample(verifier, 30., positions)
    assert result['targets']['S1']['completed']
    assert result['targets']['S1']['held_seconds'] == 10.


def test_c1_clock_starts_only_when_both_robots_are_inside_simultaneously():
    verifier = RescueVerifier(CONFIG)
    verifier.activate('C1')
    first = {'robot1': (3.8, 1.4), 'robot2': (4.5, 2.0)}
    both = {'robot1': (3.8, 1.4), 'robot2': (4.5, 1.4)}
    for tick in range(20, 40):
        result = sample(verifier, tick / 2, first)
    assert result['targets']['C1']['held_seconds'] == 0.
    for tick in range(40, 60):
        result = sample(verifier, tick / 2, both)
    assert not result['targets']['C1']['completed']
    # Losing either robot's observation also resets the joint timer.
    result = sample(verifier, 30., {'robot1': both['robot1']})
    assert not result['targets']['C1']['eligible']
    assert result['targets']['C1']['held_seconds'] == 0.
    for tick in range(61, 82):
        result = sample(verifier, tick / 2, both)
    assert result['targets']['C1']['completed']
    assert result['targets']['C1']['held_seconds'] == 10.


def test_pause_gap_and_backward_clock_do_not_create_hold_time():
    hold = ContinuousHold(10., max_gap=.5)
    hold.update(10., True)
    hold.update(10.5, True)
    for _ in range(20):
        hold.update(10.5, True)
    assert hold.elapsed == .5
    hold.update(12., True)
    assert hold.elapsed == 0.
    hold.update(1., True)
    assert hold.elapsed == 0. and not hold.completed


def test_radius_boundary_is_inclusive():
    verifier = RescueVerifier(CONFIG)
    verifier.activate('S1')
    assert sample(verifier, 10., {'robot2': (1.5, 4.1)})['targets']['S1']['eligible']


def test_clock_reset_clears_previously_completed_rescues():
    verifier = RescueVerifier(CONFIG)
    verifier.activate('S1')
    positions = {'robot2': (1.4, 4.1)}
    for tick in range(20, 41):
        result = sample(verifier, tick / 2, positions)
    assert result['targets']['S1']['completed']
    result = sample(verifier, 1., positions)
    assert result['epoch'] == 1
    assert not result['targets']['S1']['completed']


def test_executor_activation_verifies_several_targets_with_assigned_robots():
    verifier = RescueVerifier(CONFIG)
    # robot1 holds S1 while robot2 waits; C1 is active with the pair.
    verifier.set_active({'S1': ['robot1'], 'C1': ['robot1', 'robot2']})
    assert verifier.active == 'S1'
    for tick in range(1, 22):  # Zero timestamps are never valid observations.
        result = sample(verifier, tick/2, {'robot1': (1.4, 4.1), 'robot2': (4.5, 1.4)})
    assert result['targets']['S1']['completed'] and result['active_targets']['S1'] == ['robot1']
    assert not result['targets']['C1']['eligible']
    # A cooperative rescue needs two different robots, even if one name is repeated.
    verifier.set_active({'C1': ['robot2', 'robot2']})
    result = sample(verifier, 11., {'robot1': (1.4, 4.1), 'robot2': (4.5, 1.4)})
    assert not result['targets']['C1']['eligible']
    verifier.set_active({'C1': ['robot2', 'robot1']})
    for tick in range(23, 44):
        result = sample(verifier, tick/2, {'robot1': (3.8, 1.4), 'robot2': (4.5, 1.4)})
    assert result['targets']['C1']['completed'] and result['targets']['S1']['completed']


@pytest.mark.parametrize(('target', 'points', 'subject'), [
    ('S1', {'robot2': (1.4, 4.1)}, 'robot2'),
    ('C1', {'robot1': (3.8, 1.4), 'robot2': (4.5, 1.4)}, 'robot1'),
    ('C1', {'robot1': (3.8, 1.4), 'robot2': (4.5, 1.4)}, 'robot2'),
])
@pytest.mark.parametrize('invalid', ['outside', 'linear', 'angular', 'stale', 'missing'])
def test_measured_hold_requires_a_new_full_window_after_either_robot_becomes_ineligible(
        target, points, subject, invalid):
    settings = {'max_age': .25, 'max_linear_speed': .01, 'max_angular_speed': .02}
    verifier = RescueVerifier(CONFIG, settings)
    verifier.set_active({target: list(points)})

    def measured(now, fault=None):
        poses = {robot: observation(*point, now) for robot, point in points.items()}
        speeds = {robot: MeasuredVelocity(now, 0., 0.) for robot in points}
        if fault == 'outside':
            poses[subject] = observation(0., 0., now)
        elif fault == 'linear':
            speeds[subject] = MeasuredVelocity(now, .011, 0.)
        elif fault == 'angular':
            speeds[subject] = MeasuredVelocity(now, 0., .021)
        elif fault == 'stale':
            speeds[subject] = MeasuredVelocity(now - .26, 0., 0.)
        elif fault == 'missing':
            del speeds[subject]
        return verifier.sample(now, poses, speeds)['targets'][target]

    for tick in range(40, 80):
        assert not measured(tick / 4)['completed']
    assert measured(19.75)['held_seconds'] == 9.75
    result = measured(20., invalid)
    assert not result['eligible'] and result['hold_started'] is None and result['held_seconds'] == 0.
    for tick in range(81, 121):
        assert not measured(tick / 4)['completed']
    result = measured(30.25)
    assert result['completed'] and result['hold_started'] == 20.25 and result['held_seconds'] == 10.


def test_fresh_speed_after_an_unobserved_interval_restarts_the_measured_hold():
    verifier = RescueVerifier(CONFIG, {'max_age': .25, 'max_linear_speed': .01, 'max_angular_speed': .02})
    verifier.activate('S1')
    for now in (10., 10.1, 10.2, 10.55):
        result = verifier.sample(now, {'robot2': observation(1.4, 4.1, now)},
                                 {'robot2': MeasuredVelocity(now, 0., 0.)})
    assert result['targets']['S1']['eligible']
    assert result['targets']['S1']['hold_started'] == 10.55
    assert result['targets']['S1']['held_seconds'] == 0.
