"""Run the mission executor against timestamped robot snapshots without ROS."""

from collections.abc import Mapping
from dataclasses import dataclass
from enum import StrEnum
from itertools import count
import math
from typing import Protocol

from .executor import (
    MODEL_DEFAULTS, ExecutorInputs, MissionExecutor, MissionState, RobotState, prepare_mission_model,
)
from .geometry import Pose2D
from .mission_plan import target_catalog, validate_plan
from .verification import LocalizedPose, MeasuredVelocity, RescueVerifier


class NavigationStatus(StrEnum):
    PENDING = 'PENDING'
    ACTIVE = 'ACTIVE'  # The adapter accepted the goal.
    SUCCEEDED = 'SUCCEEDED'
    FAILED = 'FAILED'
    REJECTED = 'REJECTED'
    CANCELED = 'CANCELED'


@dataclass(frozen=True)
class NavigationGoal:
    id: int
    robot: str
    frame: str
    pose: Pose2D
    label: str


@dataclass(frozen=True)
class BackupGoal:
    id: int
    robot: str
    frame: str
    distance: float
    label: str = 'departure'


@dataclass(frozen=True)
class NavigationReport:
    goal_id: int
    status: NavigationStatus
    traffic_waiting: bool = False


@dataclass
class _GoalProgress:
    goal: NavigationGoal | BackupGoal
    status: NavigationStatus = NavigationStatus.PENDING


@dataclass(frozen=True)
class RobotObservation:
    stamp: float
    frame: str
    available: bool
    localized: bool
    estimate: LocalizedPose | None
    navigation: NavigationReport | None = None
    velocity: MeasuredVelocity | None = None


class RobotAdapter(Protocol):
    """Robot IDs key each snapshot. Observation times share the coordinator clock.

    Each tick requires a new snapshot from every configured robot. The adapter
    owns motion and publishes acceptance and terminal status for the current goal.
    Cancel must retire a goal before the adapter accepts a replacement. A stopped
    or idle robot remains stopped until a subsequent dispatch is accepted.
    """

    def observe(self, now: float) -> Mapping[str, RobotObservation]: ...

    def dispatch(self, goal: NavigationGoal | BackupGoal) -> None: ...

    def cancel(self, goal: NavigationGoal | BackupGoal) -> None: ...

    def stop(self, robot: str) -> None: ...


class EdgeCoordinator:
    """Run one development mission with the existing allocation and hold logic."""

    def __init__(self, config, grid, footprint, adapter: RobotAdapter, *, stationarity=None, depart_after_rescue=False):
        self.adapter = adapter
        self.frame = config['map_frame']
        self.robots = tuple(config['robots'])
        self.localization = config['localization']
        self.settings = {**MODEL_DEFAULTS, **(config.get('executor') or {})}
        if not depart_after_rescue:
            self.settings['departure_distance'] = 0.
        self.catalog = target_catalog(config)
        self.geometry, self.travel = prepare_mission_model(config['targets'], grid, footprint, self.settings)
        for name, target in config['targets'].items():
            item = self.geometry[name]
            if target.get('staging') and any(
                    not grid.pose_is_free(Pose2D(*pose), footprint, padding=.03) for pose in item['staging']):
                raise ValueError(f'{name} has a staging pose that collides with the map')
        self.verifier = RescueVerifier(config, stationarity)
        self.verification = None
        self.mission = None
        self.last_tick = None
        self.stopped = False
        self.observed_at = {}
        self.ready_samples = dict.fromkeys(self.robots, 0)
        self._goals = {}
        self.goal_ids = count(1)

    def submit_plan(self, raw_plan, *, defer_fleet_size=False):
        """Validate structured tasks using the existing planner's catalog rules."""
        if self.mission is not None or self.stopped:
            raise RuntimeError('The coordinator accepts one mission per instance')
        plan = validate_plan(raw_plan, self.catalog, len(self.robots), defer_fleet_size=defer_fleet_size)
        if not plan['valid']:
            raise ValueError(plan['reason'])
        self.mission = MissionExecutor(plan, self.geometry, self.robots, self.travel, self.settings)
        return plan

    def tick(self, now: float):
        mission = self.mission
        if self.stopped or mission is None or mission.terminal:
            return
        if not math.isfinite(now) or now <= 0 or (self.last_tick is not None and now <= self.last_tick):
            self.stop('Coordinator clock is invalid or did not advance')
            raise ValueError('Coordinator time must be finite, positive and strictly increasing')
        self.last_tick = now
        observations = self.adapter.observe(now)
        estimates, traffic_waits = {}, set()
        for robot in self.robots:
            observation = observations.get(robot)
            if observation is None or not self._valid_observation(robot, observation, now):
                self.ready_samples[robot] = 0
                continue
            self.ready_samples[robot] += 1
            estimates[robot] = observation.estimate
            report = observation.navigation
            progress = self._goals.get(robot)
            if (report is not None and progress is not None and report.goal_id == progress.goal.id
                    and progress.status in (NavigationStatus.PENDING, NavigationStatus.ACTIVE)
                    and isinstance(report.status, NavigationStatus)
                    and report.status != NavigationStatus.PENDING):
                progress.status = report.status
                if report.status == NavigationStatus.ACTIVE and report.traffic_waiting:
                    traffic_waits.add(robot)

        localized = {robot: robot in estimates and self.ready_samples[robot] >= self.localization['ready_samples']
                     for robot in self.robots}
        if mission.state == MissionState.EXECUTING and not all(localized.values()):
            lost = ', '.join(robot for robot in self.robots if not localized[robot])
            self.stop(f'Missing, stale or invalid robot state: {lost}')
            return

        # Start the fixture hold only after the executor processes goal success.
        at_slots = {robot: estimate for robot, estimate in estimates.items()
                    if mission.robots[robot].state == RobotState.IN_SLOT}
        verification_time = now
        velocities = {}
        if self.verifier.stationarity is not None:
            # Use source time for the hold and reject velocity that has aged in transit.
            verification_time = min((observations[robot].stamp for robot in estimates), default=now)
            for robot in at_slots:
                velocity = observations[robot].velocity
                if velocity is not None and 0. <= now - velocity.stamp <= self.verifier.stationarity['max_age']:
                    velocities[robot] = velocity
        self.verification = self.verifier.sample(verification_time, at_slots, velocities)
        poses = {robot: (item.pose.x, item.pose.y, item.pose.yaw) for robot, item in estimates.items()}
        navigation = {robot: progress.status for robot, progress in self._goals.items()}
        inputs = ExecutorInputs(ready=True, localized=localized, poses=poses,
                                navigation=navigation, verification=self.verification['targets'],
                                traffic_waits=traffic_waits)
        effects = mission.step(now, inputs)
        if mission.terminal:
            self.verifier.set_active({})
            self._stop_robots()
            return
        for kind, *args in effects:
            if kind == 'navigate':
                robot, pose, label = args
                self._dispatch(NavigationGoal(next(self.goal_ids), robot, self.frame, Pose2D(*pose), label))
            elif kind == 'backup':
                robot, distance = args
                self._dispatch(BackupGoal(next(self.goal_ids), robot, self.frame, distance))
            elif kind == 'cancel':
                self._cancel(args[0])
            elif kind == 'activate':
                self.verifier.set_active(args[0])
            # The mock has no costmaps to clear. The other effects carry progress information.

    def stop(self, reason='Stopped by operator'):
        if self.stopped or (self.mission is not None and self.mission.terminal):
            return
        self.stopped = True
        if self.mission is not None:
            self.mission.stop(self.last_tick or 0., reason)
        self.verifier.reset()
        self.verification = None
        self._stop_robots()

    def _valid_observation(self, robot, observation, now):
        stamp = observation.stamp
        # A newer unhealthy observation also supersedes any older healthy one.
        if not self.observed_at.get(robot, 0.) < stamp <= now:
            return False
        self.observed_at[robot] = stamp
        return (now - stamp <= self.localization['max_observation_gap']
                and observation.frame == self.frame and observation.available is True
                and observation.localized is True and observation.estimate is not None
                and observation.estimate.valid(now, self.localization))

    def _cancel(self, robot):
        progress = self._goals.pop(robot, None)
        if progress is not None and progress.status in (NavigationStatus.PENDING, NavigationStatus.ACTIVE):
            self.adapter.cancel(progress.goal)

    def _dispatch(self, goal):
        self._cancel(goal.robot)
        self._goals[goal.robot] = _GoalProgress(goal)
        self.adapter.dispatch(goal)

    def _stop_robots(self):
        for robot in self.robots:
            self._cancel(robot)
            self.adapter.stop(robot)
