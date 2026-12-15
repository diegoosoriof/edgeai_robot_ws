"""Use the production upload and parked-robot SSH commands with a local stand-in."""

import json
import os
from hashlib import sha256
from types import SimpleNamespace

from edgeai_aruco.parked_edge import fetch_map, send_report
from edgeai_aruco.stage1_export import export_stage1
from edgeai_aruco.stage1_upload import upload_snapshot

import pytest

import yaml


RUN = '20261212T181313Z_cae08c9c'
ALIAS = 'team-edge'


@pytest.fixture
def edge(tmp_path, monkeypatch):
    """Keep both ends of all transfers in private test directories."""
    home = tmp_path / 'team home'
    home.mkdir()
    ssh = tmp_path / 'ssh'
    ssh.write_text("""#!/bin/sh
set -eu
while [ "$#" -gt 1 ]; do shift; done
case "${FAKE_SSH:-}" in
    fail) exit 255 ;;
    lose) sh -c "$1" >/dev/null ;;
    *) exec sh -c "$1" ;;
esac
""")
    ssh.chmod(0o700)
    monkeypatch.setenv('HOME', str(home))
    monkeypatch.delenv('EDGEAI_EDGE_ROOT', raising=False)
    monkeypatch.setenv('PATH', str(tmp_path), prepend=os.pathsep)
    return home / 'edgeai-stage1'


@pytest.fixture
def uploaded(edge, tmp_path):
    """Build the same map pair and checksums that Robot 1 sends to Edge."""
    run = tmp_path / RUN
    run.mkdir()
    origin = SimpleNamespace(orientation=SimpleNamespace(x=0., y=0., z=0., w=1.),
                             position=SimpleNamespace(x=0., y=0.))
    grid = SimpleNamespace(header=SimpleNamespace(frame_id='map'), data=[0, 100, -1, 0],
                           info=SimpleNamespace(width=2, height=2, resolution=.05, origin=origin))
    robot = {'robot_id': 'robot1', 'x': 1., 'y': 0., 'yaw': 0., 'status': 'localized', 'stamp_s': 2.}
    submission = export_stage1(run / 'submission', grid, 2., [], [robot],
                               organizer_transform={'frame_id': 'world', 'pose': [0., .3, -.5]})
    upload_snapshot(submission, ALIAS)
    return edge / 'incoming' / RUN


def test_custom_home_for_all_clients(uploaded, tmp_path, monkeypatch):
    """Keep parked clients, Dopey and Edge on the same optional private path."""
    location = tmp_path / 'approved_team'
    monkeypatch.setenv('EDGEAI_EDGE_ROOT', str(location))
    assert fetch_map(ALIAS, 'current', tmp_path / 'downloads') is None
    upload_snapshot(tmp_path / RUN / 'submission', ALIAS)
    run, revision = fetch_map(ALIAS, 'current', tmp_path / 'downloads')
    assert run == RUN
    report = dict(robot_id='robot2', run_id=run, map_revision=revision, frame_id='map',
                  status='localized', stationary=True, x=1., y=2., yaw=0., stamp_ns=10, reported_ns=20)
    send_report(ALIAS, report)
    assert json.loads((location / 'incoming' / RUN / 'poses/robot2.json').read_text()) == report
    assert not (uploaded / 'poses').exists()


def test_waits_until_requested_upload_is_available(edge, tmp_path, monkeypatch):
    """Absence is normal, while broken SSH or malformed pointers are errors."""
    dest = tmp_path / 'downloads'
    assert fetch_map(ALIAS, 'current', dest) is None
    assert fetch_map(ALIAS, RUN, dest) is None
    edge.mkdir()
    (edge / 'current').write_text('../../other')
    with pytest.raises(RuntimeError, match='Invalid run ID'):
        fetch_map(ALIAS, 'current', dest)
    with pytest.raises(ValueError):
        fetch_map(ALIAS, '/other', dest)
    with pytest.raises(ValueError):
        fetch_map('-F', RUN, dest)
    monkeypatch.setenv('FAKE_SSH', 'fail')
    with pytest.raises(RuntimeError, match='255'):
        fetch_map(ALIAS, RUN, dest)
    assert not dest.exists()


def test_fetch_pins_revision_and_only_installs_map_pair(uploaded, tmp_path):
    """A watcher ignores old maps while a pinned restart can resume the same run."""
    dest = tmp_path / 'downloads'
    assert fetch_map(ALIAS, 'current', dest, not_before='20261212T181314Z') is None
    assert not dest.exists()
    run, revision = fetch_map(ALIAS, 'current', dest, not_before=RUN[:16])
    assert run == RUN
    assert revision == yaml.safe_load((uploaded / 'robot1/map.yaml').read_text())['map_revision']
    assert {file.name: file.read_bytes() for file in (dest / RUN).iterdir()} == {
        name: (uploaded / 'robot1' / name).read_bytes() for name in ('map.yaml', 'map.pgm')}
    assert fetch_map(ALIAS, RUN, dest, not_before='20261212T181314Z') == (run, revision)
    (dest / RUN / 'map.yaml').write_text('modified')
    with pytest.raises(ValueError, match='conflicts'):
        fetch_map(ALIAS, RUN, dest)
    assert (dest / RUN / 'map.yaml').read_text() == 'modified'


@pytest.mark.parametrize('bad', ['image', 'revision', 'frame', 'path'])
def test_invalid_map_never_reaches_localization(uploaded, tmp_path, bad):
    """Validate the revision and frame even when file checksums are consistent."""
    source = uploaded / 'robot1'
    if bad == 'image':
        (source / 'map.pgm').write_bytes(b'truncated')
    else:
        path = source / 'map.yaml'
        metadata = yaml.safe_load(path.read_text())
        key, value = {'revision': ('resolution', .1), 'frame': ('frame_id', 'odom'),
                      'path': ('image', '../other.pgm')}[bad]
        metadata[key] = value
        path.write_text(yaml.safe_dump(metadata))
        (uploaded / 'frozen.sha256').write_text(''.join(
            f'{sha256(f.read_bytes()).hexdigest()}  {f.name}\n' for f in source.iterdir()))
    dest = tmp_path / 'downloads'
    with pytest.raises((RuntimeError, ValueError)):
        fetch_map(ALIAS, RUN, dest)
    assert not (dest / RUN).exists()


@pytest.fixture
def report(uploaded):
    """Provide one position that refers to the uploaded map revision."""
    revision = yaml.safe_load((uploaded / 'robot1/map.yaml').read_text())['map_revision']
    return {'robot_id': 'robot2', 'run_id': RUN, 'map_revision': revision, 'frame_id': 'map',
            'status': 'localized', 'x': .1, 'y': -.3, 'yaw': 1., 'stationary': True,
            'stamp_ns': 100, 'reported_ns': 200}


def test_reports_update_each_robot_independently_and_reject_stale_data(uploaded, report, monkeypatch):
    """A lost receipt is retryable, and loss of localization clears the last pose."""
    monkeypatch.setenv('FAKE_SSH', 'lose')
    with pytest.raises(RuntimeError, match='receipt'):
        send_report(ALIAS, report)
    monkeypatch.delenv('FAKE_SSH')
    for robot in ('robot2', 'robot3', 'robot4'):
        send_report(ALIAS, {**report, 'robot_id': robot})
    later = {**report, 'status': 'unavailable', 'stationary': False, 'stamp_ns': None,
             'x': None, 'y': None, 'yaw': None, 'reported_ns': 300}
    send_report(ALIAS, later)
    with pytest.raises(RuntimeError, match='Stale'):
        send_report(ALIAS, report)
    with pytest.raises(RuntimeError, match='conflicting'):
        send_report(ALIAS, {**report, 'reported_ns': 300})
    assert {file.stem: json.loads(file.read_text()) for file in (uploaded / 'poses').iterdir()} == {
        'robot2': later, 'robot3': {**report, 'robot_id': 'robot3'}, 'robot4': {**report, 'robot_id': 'robot4'}}


@pytest.mark.parametrize('change', [
    {'run_id': 'current'}, {'robot_id': 'robot1'}, {'robot_id': '../other'}, {'frame_id': 'odom'},
    {'x': float('nan')}, {'status': 'unlocalized'}, {'stamp_ns': 201}, {'stamp_ns': None},
    {'stationary': 1}, {'stationary': False}, {'map_revision': 'a' * 64}, {'run_id': '20261213T010101Z_12345678'},
])
def test_rejects_unbound_or_invalid_pose_reports(uploaded, report, change):
    """Only valid, revision-bound data from parked robots can create pose files."""
    with pytest.raises((RuntimeError, ValueError)):
        send_report(ALIAS, {**report, **change})
    assert not (uploaded / 'poses').exists()


def test_ready_robot_can_read_only_its_matching_pending_command(uploaded, report):
    """Malformed or misdirected commands never prevent pose updates or change command files."""
    command = {key: report[key] for key in ('robot_id', 'run_id', 'map_revision')}
    command['command_id'] = 'pending-01'
    path = uploaded / 'commands/robot2.json'
    path.parent.mkdir()
    path.write_text('broken')
    assert send_report(ALIAS, report) is None
    for wrong in ({'robot_id': 'robot3'}, {'run_id': 'old'}, {'map_revision': '0' * 64}, {'command_id': ' '}):
        path.write_text(json.dumps({**command, **wrong}))
        assert send_report(ALIAS, report) is None
    path.write_text(json.dumps(command))
    assert send_report(ALIAS, report) == command
    later = {**report, 'reported_ns': 400, 'status': 'unlocalized', 'x': None, 'y': None, 'yaw': None}
    assert send_report(ALIAS, later) is None
    assert json.loads((uploaded / 'poses/robot2.json').read_text()) == later
    assert path.read_text() == json.dumps(command)
