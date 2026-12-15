"""Deterministic local exercise of the headless coordinator and rescue fixtures."""

import argparse
import json
from pathlib import Path

from .configuration import load_mission_config
from .edge_coordinator import EdgeCoordinator, NavigationReport, NavigationStatus, RobotObservation
from .edge_inputs import load_reference_map
from .geometry import Pose2D
from .instruction_interpreter import interpret_instruction
from .mission_plan import target_catalog
from .verification import LocalizedPose


# Collision envelope of the existing simulation model, in base_footprint.
SIMULATION_FOOTPRINT = [(-.23, -.17), (.20, -.17), (.20, .17), (-.23, .17)]


def load_fixtures(workspace):
    rescue = workspace / 'src/edgeai_rescue'
    arena = workspace / 'src/edgeai_robot_description'
    config = load_mission_config(rescue / 'config/mission.yaml', arena)
    return config, load_reference_map(rescue / 'maps/rescue_reference.yaml')


class MockRobotAdapter:
    """Accept on the next poll and report arrival on the following poll."""

    def __init__(self, starts, frame):
        self.poses = {robot: Pose2D(**pose) for robot, pose in starts.items()}
        self.frame = frame
        self.active_goals = {}
        self.reports = {}
        self.dispatched = []
        self.canceled = []
        self.stopped = set()

    def observe(self, now):
        for robot, goal in list(self.active_goals.items()):
            if self.reports[robot].status == NavigationStatus.PENDING:
                self.reports[robot] = NavigationReport(goal.id, NavigationStatus.ACTIVE)
            else:
                self.poses[robot] = goal.pose
                self.reports[robot] = NavigationReport(goal.id, NavigationStatus.SUCCEEDED)
                del self.active_goals[robot]
        return {robot: RobotObservation(now, self.frame, True, True,
                                        LocalizedPose(pose, now, now, now, .001, .001), self.reports.get(robot))
                for robot, pose in self.poses.items()}

    def dispatch(self, goal):
        if goal.robot in self.active_goals:
            raise RuntimeError(f'{goal.robot} still has an active mock goal')
        self.dispatched.append(goal)
        self.active_goals[goal.robot] = goal
        self.reports[goal.robot] = NavigationReport(goal.id, NavigationStatus.PENDING)
        self.stopped.discard(goal.robot)

    def cancel(self, goal):
        if self.active_goals.get(goal.robot) == goal:
            self.canceled.append(goal)
            self.reports[goal.robot] = NavigationReport(goal.id, NavigationStatus.CANCELED)
            del self.active_goals[goal.robot]

    def stop(self, robot):
        if robot in self.active_goals:
            self.cancel(self.active_goals[robot])
        self.stopped.add(robot)


def run_demo(workspace):
    config, grid = load_fixtures(workspace)
    adapter = MockRobotAdapter(config['robots'], config['map_frame'])
    coordinator = EdgeCoordinator(config, grid, SIMULATION_FOOTPRINT, adapter)
    coordinator.submit_plan({'tasks': [{'id': 'normal', 'target': 'S1'},
                                       {'id': 'cooperative', 'target': 'C1', 'depends_on': ['normal']}]})
    return _run_mock_coordinator(coordinator)


def _run_mock_coordinator(coordinator):
    for step in range(1, 601):
        coordinator.tick(step / 10.)
        if coordinator.mission.terminal:
            break
    else:
        coordinator.stop('Mock run reached its time limit')
    return coordinator.mission.summary()


def run_instruction_demo(workspace, instruction, client, **options):
    """Run one interpreted instruction through the coordinator and mock adapter."""
    config, grid = load_fixtures(workspace)
    adapter = MockRobotAdapter(config['robots'], config['map_frame'])
    result = interpret_instruction(instruction, target_catalog(config), list(config['robots']), client, **options)
    mission = None
    if result['outcome'] == 'accepted':
        coordinator = EdgeCoordinator(config, grid, SIMULATION_FOOTPRINT, adapter)
        coordinator.submit_plan({'tasks': result['plan']['tasks']})
        mission = _run_mock_coordinator(coordinator)
    return {'interpretation': result, 'mission': mission, 'dispatches': list(adapter.dispatched)}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--workspace', type=Path, default=Path.cwd(), help='source checkout containing the fixtures')
    summary = run_demo(parser.parse_args(argv).workspace)
    print(json.dumps({'mode': 'mock', 'mission': summary}, indent=2))
    return 0 if all(task['state'] == 'COMPLETED' for task in summary['tasks'].values()) else 1


if __name__ == '__main__':
    raise SystemExit(main())
