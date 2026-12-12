"""Exercise the standalone coordinator and its robot adapter contract."""

from dataclasses import replace
from pathlib import Path
import subprocess
import sys

import numpy as np
import pytest

import edgeai_rescue.executor as executor_module
from edgeai_rescue.executor import MODEL_DEFAULTS
from edgeai_rescue.edge_coordinator import EdgeCoordinator, NavigationReport, NavigationStatus
from edgeai_rescue.edge_demo import MockRobotAdapter, SIMULATION_FOOTPRINT, load_fixtures, run_demo
from edgeai_rescue.executor import (
    MissionExecutor, MissionState, RobotState, TaskState, prepare_mission_model,
)
from edgeai_rescue.geometry import OccupancyGrid, staging_poses
from edgeai_rescue.scheduler import Schedule, TravelModel


WORKSPACE = Path(__file__).resolve().parents[3]
NORMAL_PLAN = {'tasks': [{'id': 'normal', 'target': 'S1'}]}


@pytest.fixture
def standalone():
    config, grid = load_fixtures(WORKSPACE)
    adapter = MockRobotAdapter(config['robots'], config['map_frame'])
    return EdgeCoordinator(config, grid, SIMULATION_FOOTPRINT, adapter), adapter


def tick_range(coordinator, first, last):
    for step in range(first, last + 1):
        coordinator.tick(step / 10.)


def test_demo_imports_and_runs_with_ros_imports_blocked():
    source = """
import importlib.abc
from pathlib import Path
import sys

def forbidden(name):
    top = name.split('.')[0]
    return (top.startswith(('ament', 'rcl', 'ros', 'tf2', 'nav2', 'gazebo'))
            or top.endswith(('_msgs', '_srvs'))
            or top in {'launch', 'launch_ros', 'message_filters', 'xacro'})

attempts = []

class BlockRos(importlib.abc.MetaPathFinder):
    def find_spec(self, fullname, path=None, target=None):
        if forbidden(fullname):
            attempts.append(fullname)
            raise ImportError(f'ROS and simulation dependencies are blocked: {fullname}')

assert not any(map(forbidden, sys.modules))
sys.meta_path.insert(0, BlockRos())
workspace = Path(sys.argv[1])
sys.path.insert(0, str(workspace / 'src/edgeai_rescue'))
from edgeai_rescue.edge_demo import run_demo

assert run_demo(workspace)['state'] == 'COMPLETED'
assert not attempts, attempts
assert not any(map(forbidden, sys.modules))
"""
    result = subprocess.run([sys.executable, '-I', '-B', '-c', source, str(WORKSPACE)],
                            capture_output=True, text=True, timeout=30)
    assert result.returncode == 0, result.stderr


def test_initialization_and_plan_validation(standalone):
    coordinator, adapter = standalone
    assert coordinator.robots == ('robot1', 'robot2')
    assert isinstance(coordinator.travel, TravelModel)
    assert coordinator.travel.grid.data.shape == (220, 220)
    assert coordinator.mission is None
    with pytest.raises(ValueError, match='no executable tasks'):
        coordinator.submit_plan({'tasks': [{'target': 'unknown'}]})
    assert coordinator.mission is None
    assert not adapter.dispatched
    plan = coordinator.submit_plan(NORMAL_PLAN)
    assert plan['tasks'][0]['type'] == 'normal'
    assert isinstance(coordinator.mission, MissionExecutor)
    assert coordinator.mission.travel is coordinator.travel
    assert coordinator.mission.state == MissionState.WAITING_FOR_READY


def test_shared_model_retains_opt_in_staging_fallback(monkeypatch):
    config, grid = load_fixtures(WORKSPACE)
    targets = config['targets']
    create_staging = executor_module.staging_poses

    def reject_map_staging(target, map_grid=None, footprint=None, margin=.3):
        if map_grid is grid:
            raise ValueError(f'No collision-free staging pose for target {target["id"]}')
        return create_staging(target, map_grid, footprint, margin)

    monkeypatch.setattr('edgeai_rescue.executor.staging_poses', reject_map_staging)
    with pytest.raises(ValueError, match='No collision-free staging pose'):
        prepare_mission_model(targets, grid, SIMULATION_FOOTPRINT, MODEL_DEFAULTS)

    warnings = []
    geometry, travel = prepare_mission_model(targets, grid, SIMULATION_FOOTPRINT, MODEL_DEFAULTS,
                                             on_staging_error=warnings.append)
    assert len(warnings) == len(targets)
    assert geometry['S1']['staging'] == staging_poses(targets['S1'])
    assert travel.grid is grid


def test_shared_model_rejects_overlapping_cooperative_slots():
    grid = OccupancyGrid(np.zeros((100, 100), dtype=np.int16), .05, (-2.5, -2.5, 0.))
    targets = {'pair': {'id': 'pair', 'type': 'cooperative_rescue', 'center': [0., 0.],
                        'radius': 1., 'hold_seconds': 10.,
                        'slots': [[.1, 0., 0.], [.1, 0., 0.]]}}
    with pytest.raises(ValueError, match='enough separation'):
        prepare_mission_model(targets, grid, SIMULATION_FOOTPRINT, MODEL_DEFAULTS)


def test_schedule_dispatch_acceptance_and_completion(standalone):
    coordinator, adapter = standalone
    coordinator.submit_plan(NORMAL_PLAN)
    tick_range(coordinator, 1, 4)
    assert not adapter.dispatched
    coordinator.tick(.5)
    mission = coordinator.mission
    assert isinstance(mission.schedule, Schedule)
    assert mission.schedule.by_task()['normal'].robots == {'robot2': 0}
    goal, = adapter.dispatched
    assert goal.robot == 'robot2' and goal.frame == 'map' and goal.label == 'normal:slot0'
    assert adapter.reports[goal.robot].status == NavigationStatus.PENDING

    coordinator.tick(.6)
    assert mission.inputs.navigation[goal.robot] == NavigationStatus.ACTIVE
    coordinator.tick(.7)
    assert mission.inputs.navigation[goal.robot] == NavigationStatus.SUCCEEDED
    assert mission.inputs.poses[goal.robot] == (goal.pose.x, goal.pose.y, goal.pose.yaw)
    assert mission.robots[goal.robot].state == RobotState.IN_SLOT
    assert mission.tasks['normal'].state == TaskState.ACTIVE
    tick_range(coordinator, 8, 107)
    assert mission.tasks['normal'].state == TaskState.ACTIVE
    coordinator.tick(10.8)
    assert mission.tasks['normal'].state == TaskState.COMPLETED
    assert mission.state == MissionState.COMPLETED
    assert adapter.stopped == set(coordinator.robots)


def test_mock_cooperative_task_follows_normal_task():
    summary = run_demo(WORKSPACE)
    normal, cooperative = (summary['tasks'][name] for name in ('normal', 'cooperative'))
    assert summary['state'] == 'COMPLETED'
    assert normal['state'] == cooperative['state'] == 'COMPLETED'
    assert cooperative['activated_at'] >= normal['completed_at']
    assert cooperative['completed_at'] >= cooperative['activated_at'] + 10.
    assert len(set(cooperative['participants'])) == 2


def test_ignores_result_for_a_different_goal(standalone, monkeypatch):
    coordinator, adapter = standalone
    coordinator.submit_plan(NORMAL_PLAN)
    tick_range(coordinator, 1, 5)
    goal, = adapter.dispatched
    snapshot = adapter.observe(.6)
    snapshot[goal.robot] = replace(snapshot[goal.robot], navigation=NavigationReport(
        goal.id + 1, NavigationStatus.SUCCEEDED))
    monkeypatch.setattr(adapter, 'observe', lambda now: snapshot)
    coordinator.tick(.6)
    assert coordinator.mission.inputs.navigation[goal.robot] == NavigationStatus.PENDING
    assert coordinator.mission.robots[goal.robot].state == RobotState.TO_SLOT


def test_rejected_goal_triggers_executor_replan(standalone, monkeypatch):
    coordinator, adapter = standalone
    dispatch = adapter.dispatch

    def reject_first(goal):
        dispatch(goal)
        if len(adapter.dispatched) == 1:
            del adapter.active_goals[goal.robot]
            adapter.reports[goal.robot] = NavigationReport(goal.id, NavigationStatus.REJECTED)

    monkeypatch.setattr(adapter, 'dispatch', reject_first)
    coordinator.submit_plan(NORMAL_PLAN)
    tick_range(coordinator, 1, 120)
    first, retry = adapter.dispatched
    assert retry.id != first.id
    assert coordinator.mission.replans == 2
    assert coordinator.mission.tasks['normal'].state == TaskState.COMPLETED


def test_unhealthy_state_prevents_starting(standalone, monkeypatch):
    coordinator, adapter = standalone
    coordinator.submit_plan(NORMAL_PLAN)
    observe = adapter.observe

    def unavailable(now):
        snapshot = observe(now)
        snapshot['robot1'] = replace(snapshot['robot1'], available=False)
        return snapshot

    monkeypatch.setattr(adapter, 'observe', unavailable)
    tick_range(coordinator, 1, 7)
    assert coordinator.mission.state == MissionState.WAITING_FOR_READY
    assert not adapter.dispatched


@pytest.mark.parametrize('bad_observation', [
    None,
    {'stamp': .6},  # Newer than the last sample, but too old for this tick.
    {'stamp': .5},  # Replay of a previous sample.
    {'stamp': 1.3},
    {'stamp': float('nan')},
    {'frame': 'odom'},
    {'available': False},
    {'localized': False},
    {'estimate': None},
], ids=['missing', 'stale', 'replayed', 'future', 'nan', 'frame', 'unavailable', 'unlocalized', 'no-pose'])
def test_invalid_state_stops_the_mission(standalone, monkeypatch, bad_observation):
    coordinator, adapter = standalone
    coordinator.submit_plan(NORMAL_PLAN)
    tick_range(coordinator, 1, 5)
    goal, = adapter.dispatched
    observe = adapter.observe
    snapshot = observe(1.2)
    if bad_observation is None:
        del snapshot[goal.robot]
    else:
        snapshot[goal.robot] = replace(snapshot[goal.robot], **bad_observation)
    monkeypatch.setattr(adapter, 'observe', lambda now: snapshot)
    coordinator.tick(1.2)
    monkeypatch.setattr(adapter, 'observe', observe)
    coordinator.tick(1.3)
    assert coordinator.mission.state == MissionState.STOPPED
    assert goal.robot in coordinator.mission.reason
    assert coordinator.mission.tasks['normal'].state != TaskState.COMPLETED
    assert adapter.dispatched == adapter.canceled == [goal]
    assert adapter.stopped == set(coordinator.robots)


def test_operator_stop_cancels_pending_goal(standalone):
    coordinator, adapter = standalone
    coordinator.submit_plan(NORMAL_PLAN)
    tick_range(coordinator, 1, 5)
    goal, = adapter.dispatched
    coordinator.stop()
    assert coordinator.mission.state == MissionState.STOPPED
    assert adapter.canceled == [goal]
    assert adapter.stopped == set(coordinator.robots)


def test_stale_scan_invalidates_an_unfinished_hold(standalone, monkeypatch):
    coordinator, adapter = standalone
    coordinator.submit_plan(NORMAL_PLAN)
    tick_range(coordinator, 1, 30)
    hold = coordinator.verifier.holds['S1']
    assert 0 < hold.elapsed < hold.duration
    snapshot = adapter.observe(3.1)
    observation = snapshot['robot2']
    snapshot['robot2'] = replace(observation, estimate=replace(observation.estimate, scan_stamp=2.))
    monkeypatch.setattr(adapter, 'observe', lambda now: snapshot)
    coordinator.tick(3.1)
    assert coordinator.mission.state == MissionState.STOPPED
    assert hold.elapsed == 0
    assert not hold.completed
