"""Verify the parked worker without starting SSH, ROS or any robot drivers."""

import json
import os
from types import SimpleNamespace

from edgeai_aruco import parked_robot

import pytest


RUN = '20261212T181313Z_cae08c9c'
REVISION = 'f' * 64


def options(robot):
    """Supply measured frames explicitly for tests."""
    return parked_robot.parse_args([robot, '--edge-ssh', 'team-edge', '--odom-frame', 'odom',
                                    '--base-frame', 'base_link', '--run-id', RUN])


@pytest.mark.parametrize(('robot', 'domain'), [('robot2', '5'), ('robot3', '0'), ('robot4', '2')])
def test_parked_launch_uses_own_domain_and_verified_map(monkeypatch, tmp_path, robot, domain):
    """Override an inherited explorer domain only for the localization subprocess."""
    monkeypatch.setenv('ROS_DOMAIN_ID', '3')
    monkeypatch.setattr(parked_robot.subprocess, 'Popen', lambda command, **kwargs: (command, kwargs))
    command, kwargs = parked_robot.launch_localization(options(robot), tmp_path / RUN, REVISION)
    assert kwargs['env']['ROS_DOMAIN_ID'] == domain and os.environ['ROS_DOMAIN_ID'] == '3'
    assert command[:4] == ['ros2', 'launch', 'edgeai_aruco', 'part1_localization.launch.py']
    assert {f'robot_id:={robot}', f'run_id:={RUN}', f'map_revision:={REVISION}',
            f'map_yaml:={tmp_path / RUN / "map.yaml"}', 'use_sim_time:=false'} <= set(command)
    assert kwargs['start_new_session']


def test_explorer_cannot_run_as_parked_robot():
    """Prevent accidentally launching a second localization source on Dopey."""
    with pytest.raises(SystemExit):
        options('robot1')


def test_worker_waits_through_offline_and_missing_map(monkeypatch, tmp_path):
    """Retry the same request without switching to an older available run."""
    attempts = [RuntimeError('offline'), None, (RUN, REVISION)]

    def fetch(target, run, directory, **kwargs):
        assert run == RUN and target == 'team-edge' and directory == tmp_path
        outcome = attempts.pop(0)
        if isinstance(outcome, Exception):
            raise outcome
        return outcome

    monkeypatch.setattr(parked_robot, 'fetch_map', fetch)
    monkeypatch.setattr(parked_robot.time, 'sleep', lambda delay: None)
    assert parked_robot.wait_for_map(options('robot3'), tmp_path, None) == (RUN, REVISION)
    assert not attempts


def test_pose_loop_uses_only_latest_report_and_clears_pending_command(monkeypatch, tmp_path):
    """Skip old local data, recover SSH, and invalidate commands on lost localization."""
    directory = tmp_path / RUN
    directory.mkdir()
    now = 5_000_000_000
    monkeypatch.setattr(parked_robot.time, 'time_ns', lambda: now)
    monkeypatch.setattr(parked_robot.time, 'sleep', lambda delay: None)
    stamps = iter([1, now - 4, now - 3, now - 2, now - 2, now - 1])
    sent = []
    pending = directory / 'pending_command.json'

    def poll():
        stamp = next(stamps, None)
        if stamp is None:
            return 1
        row = {'robot_id': 'robot4', 'run_id': RUN, 'map_revision': REVISION, 'reported_ns': stamp,
               'status': 'unavailable' if stamp == now - 1 else 'localized'}
        (directory / 'pose.json').write_text(json.dumps(row))

    def send(target, report, **kwargs):
        sent.append(report['reported_ns'])
        if len(sent) == 1:
            raise RuntimeError('lost connection')
        if report['status'] == 'localized':
            return {'command_id': 'passive'}
        assert json.loads(pending.read_text()) == {'command_id': 'passive'}

    monkeypatch.setattr(parked_robot, 'send_report', send)
    with pytest.raises(RuntimeError, match='exited'):
        parked_robot.report_poses(options('robot4'), directory, REVISION,
                                  SimpleNamespace(poll=poll, returncode=1), now - 4, None)
    assert sent == [now - 3, now - 2, now - 1]
    assert not pending.exists()
