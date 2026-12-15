"""Exercise the uploader's real receiver command with a local stand-in for SSH."""

import json
import os
import subprocess
import tarfile
from io import BytesIO
from pathlib import Path
from types import SimpleNamespace

from edgeai_aruco.stage1_export import export_stage1
from edgeai_aruco import stage1_upload
from edgeai_aruco.stage1_upload import upload_snapshot

import pytest


FILES = {'map.pgm', 'map.yaml', 'targets.csv', 'robots.csv'}


@pytest.fixture
def snapshot(tmp_path, monkeypatch):
    """Run the actual receiver command under a temporary home directory."""
    home = tmp_path / 'edge home'
    home.mkdir()
    ssh = tmp_path / 'ssh'
    ssh.write_text(r"""#!/bin/sh
set -eu
printf '%s\0' "$@" >> "$HOME/ssh.args"
while [ "$#" -gt 1 ]; do shift; done
case "${FAKE_SSH:-}" in
    fail) exit 255 ;;
    truncate) head -c 100 | sh -c "$1" ;;
    corrupt) LC_ALL=C sed 's/robot1,/robot9,/g' | sh -c "$1" ;;
    lost_receipt) sh -c "$1" >/dev/null ;;
    *) exec sh -c "$1" ;;
esac
""")
    ssh.chmod(0o700)
    monkeypatch.setenv('HOME', str(home))
    monkeypatch.delenv('EDGEAI_EDGE_ROOT', raising=False)
    monkeypatch.setenv('PATH', str(tmp_path), prepend=os.pathsep)

    run = tmp_path / '20261212T181313Z_cae08c9c'
    run.mkdir()
    origin = SimpleNamespace(orientation=SimpleNamespace(x=0., y=0., z=0., w=1.),
                             position=SimpleNamespace(x=0., y=0.))
    grid = SimpleNamespace(header=SimpleNamespace(frame_id='map'), data=[0, 100, -1, 0],
                           info=SimpleNamespace(width=2, height=2, resolution=.05, origin=origin))
    robot = {'robot_id': 'robot1', 'x': 0., 'y': 0., 'yaw': 0., 'status': 'localized', 'stamp_s': 4.}
    submission = export_stage1(run / 'submission', grid, 4., [], [robot])
    return submission, home / 'edgeai-stage1' / 'incoming' / run.name


@pytest.mark.parametrize('bad_root', ('relative', '/edge/../etc', '/edge;pwd', '/edge/$(pwd)', '/'))
def test_invalid_edge_path_does_not_open_ssh(snapshot, monkeypatch, bad_root):
    """Reject invalid remote paths before transfer."""
    monkeypatch.setenv('EDGEAI_EDGE_ROOT', bad_root)
    with pytest.raises(ValueError, match='EDGEAI_EDGE_ROOT'):
        upload_snapshot(snapshot[0], 'team-edge')
    assert not (Path.home() / 'ssh.args').exists()


def test_upload_only_the_frozen_robot1_inputs_and_repeat_safely(snapshot):
    """Exclude evidence logs and preserve the original bytes across retries."""
    submission, dest = snapshot
    (submission / 'extra.log').write_text('private')
    (submission.parent / 'detections.jsonl').write_text('private')
    original = {name: (submission / name).read_bytes() for name in FILES}

    result = upload_snapshot(submission, 'team-edge')
    args = (Path.home() / 'ssh.args').read_text().split('\0')
    assert args[-3] == 'team-edge'
    assert {'BatchMode=yes', 'StrictHostKeyChecking=yes', 'ForwardAgent=no'} <= set(args[:-3])
    assert result == f'team-edge:edgeai-stage1/incoming/{dest.name}/robot1'
    assert upload_snapshot(submission, 'team-edge') == result
    assert set(dest.parent.iterdir()) == {dest}
    assert {path.name for path in dest.iterdir()} == {'robot1', 'frozen.sha256'}
    assert {p.name: p.read_bytes() for p in (dest / 'robot1').iterdir()} == original
    assert {name: (submission / name).read_bytes() for name in FILES} == original
    assert (dest / 'frozen.sha256').read_bytes() == (submission.parent / 'frozen.sha256').read_bytes()
    subprocess.run(['sha256sum', '-c', '../frozen.sha256'], cwd=dest / 'robot1', check=True)


def test_hardware_epoch_is_exact_frozen_and_separate_from_robot1_files(snapshot, monkeypatch):
    """Include just the start timestamp and verify its integrity on both ends."""
    submission, dest = snapshot
    started_ns = 1_797_099_193_123_456_789
    summary = submission.parent / 'timing_summary.json'
    summary.write_text(json.dumps({'started_ns': started_ns, 'targets': ['private']}))
    monkeypatch.setenv('FAKE_SSH', 'fail')
    with pytest.raises(RuntimeError):
        upload_snapshot(submission, 'team-edge')
    monkeypatch.delenv('FAKE_SSH')
    summary.write_text(json.dumps({'started_ns': started_ns + 1}))
    with pytest.raises(RuntimeError, match='changed'):
        upload_snapshot(submission, 'team-edge')
    assert not dest.exists()
    summary.write_text(json.dumps({'started_ns': started_ns, 'targets': ['updated']}))
    upload_snapshot(submission, 'team-edge')
    upload_snapshot(submission, 'team-edge')
    assert {path.name for path in dest.iterdir()} == {'robot1', 'frozen.sha256', 'started_ns'}
    assert {path.name for path in (dest / 'robot1').iterdir()} == FILES
    assert (dest / 'started_ns').read_bytes() == f'{started_ns}\n'.encode()
    for path in (submission, dest / 'robot1'):
        subprocess.run(['sha256sum', '-c', '../frozen.sha256'], cwd=path, check=True)
    (dest / 'started_ns').write_text('999\n')
    with pytest.raises(RuntimeError):
        upload_snapshot(submission, 'team-edge')
    assert (dest / 'started_ns').read_text() == '999\n'


def test_legacy_float_time_does_not_create_an_epoch(snapshot):
    """Legacy data may be uploaded without pretending to know exact start time."""
    submission, dest = snapshot
    (submission.parent / 'timing_summary.json').write_text('{"started_ros_time_s": 1797099193.123}')
    upload_snapshot(submission, 'team-edge')
    assert not (dest / 'started_ns').exists()


@pytest.mark.parametrize('bad', [0, -1, 123.0, True, None, '123'])
def test_invalid_epoch_is_rejected_before_upload(snapshot, bad):
    """An explicitly provided timestamp must be a positive integer."""
    submission, _ = snapshot
    (submission.parent / 'timing_summary.json').write_text(json.dumps({'started_ns': bad}))
    with pytest.raises(ValueError, match='started_ns'):
        upload_snapshot(submission, 'team-edge')
    assert not (Path.home() / 'ssh.args').exists()


@pytest.mark.parametrize('conflict', ['corrupt_copy', 'different_manifest'])
def test_upload_refuses_conflicting_snapshot_for_the_same_run(snapshot, conflict):
    """Protect an existing run even when its manifest matches the incoming one."""
    submission, dest = snapshot
    upload_snapshot(submission, 'team-edge')
    targets = dest / 'robot1' / 'targets.csv'
    targets.write_bytes(b'conflicting data')
    if conflict == 'different_manifest':
        changed = subprocess.check_output(['sha256sum', *sorted(FILES)], cwd=dest / 'robot1')
        (dest / 'frozen.sha256').write_bytes(changed)
    with pytest.raises(RuntimeError):
        upload_snapshot(submission, 'team-edge')
    assert targets.read_bytes() == b'conflicting data'


@pytest.mark.parametrize('failure', ['fail', 'truncate', 'corrupt'])
def test_failed_upload_does_not_publish_partial_data_and_can_retry(snapshot, monkeypatch, failure):
    """A failed transfer leaves the inbox ready for a clean retry."""
    submission, dest = snapshot
    monkeypatch.setenv('FAKE_SSH', failure)
    with pytest.raises(RuntimeError):
        upload_snapshot(submission, 'robot@team-edge')
    assert not dest.exists()
    assert not list(dest.parent.glob('.upload.*'))
    monkeypatch.delenv('FAKE_SSH')
    upload_snapshot(submission, 'robot@team-edge')
    assert (dest / 'robot1' / 'map.pgm').read_bytes() == (submission / 'map.pgm').read_bytes()


def test_missing_receipt_is_not_success_but_same_upload_can_be_confirmed(snapshot, monkeypatch):
    """A lost SSH response may follow a successful remote rename."""
    submission, dest = snapshot
    monkeypatch.setenv('FAKE_SSH', 'lost_receipt')
    with pytest.raises(RuntimeError, match='receipt'):
        upload_snapshot(submission, 'team-edge')
    assert dest.is_dir()
    monkeypatch.delenv('FAKE_SSH')
    upload_snapshot(submission, 'team-edge')
    assert set(dest.parent.iterdir()) == {dest}


@pytest.mark.parametrize('bad_entry', ['duplicate', 'extra', 'link', 'missing'])
def test_receiver_requires_exact_regular_files(snapshot, monkeypatch, bad_entry):
    """Malformed inputs cannot publish a run, even with a valid original manifest."""
    submission, dest = snapshot
    source = BytesIO(stage1_upload.snapshot_archive(submission))
    payload = BytesIO()
    with tarfile.open(fileobj=source) as original, tarfile.open(fileobj=payload, mode='w') as archive:
        for item in original:
            if item.name == 'robot1/map.yaml' and bad_entry in ('missing', 'link'):
                continue
            archive.addfile(item, original.extractfile(item))
        if bad_entry != 'missing':
            entry = tarfile.TarInfo('extra' if bad_entry == 'extra' else 'robot1/map.yaml')
            if bad_entry == 'link':
                entry.type, entry.linkname = tarfile.SYMTYPE, 'map.pgm'
            archive.addfile(entry)
    monkeypatch.setattr(stage1_upload, 'snapshot_archive', lambda _: payload.getvalue())
    with pytest.raises(RuntimeError, match='Unexpected upload entry|Incomplete Robot 1 upload'):
        upload_snapshot(submission, 'team-edge')
    assert not dest.exists()
    assert not (dest.parent.parent / 'current').exists()
    assert not list(dest.parent.glob('.upload.*'))


def test_retry_cannot_roll_current_map_back(snapshot):
    """Announce only a fully received run and keep a newer selection intact."""
    submission, dest = snapshot
    current = dest.parent.parent / 'current'
    upload_snapshot(submission, 'team-edge')
    assert current.read_text().strip() == dest.name
    newer = '20261212T181314Z_00000000'
    current.write_text(newer + '\n')
    upload_snapshot(submission, 'team-edge')
    assert current.read_text().strip() == newer


def test_first_attempt_pins_local_snapshot_even_when_edge_is_offline(snapshot, monkeypatch):
    """Reject changes to the exported files between attempts."""
    submission, dest = snapshot
    monkeypatch.setenv('FAKE_SSH', 'fail')
    with pytest.raises(RuntimeError):
        upload_snapshot(submission, 'team-edge')
    monkeypatch.delenv('FAKE_SSH')
    (submission / 'targets.csv').write_text('changed')
    with pytest.raises(RuntimeError, match='changed'):
        upload_snapshot(submission, 'team-edge')
    assert not dest.exists()


@pytest.mark.parametrize('alias', ['-V', 'user@edge with spaces', 'edge;other'])
def test_invalid_ssh_destinations_rejected_before_connection(snapshot, alias):
    """The target argument cannot supply SSH options or shell syntax."""
    submission, _ = snapshot
    with pytest.raises(ValueError):
        upload_snapshot(submission, alias)
    assert not (Path.home() / 'ssh.args').exists()


@pytest.mark.parametrize('invalid', ['missing_map', 'symlink_map', 'wrong_robot', 'invalid_run_id'])
def test_invalid_local_snapshot_is_not_uploaded(snapshot, invalid):
    """Check the robot, run ID and file types before invoking SSH."""
    submission, _ = snapshot
    if invalid == 'wrong_robot':
        (submission / 'robots.csv').write_text('robot_id\nrobot2\n')
    elif invalid == 'invalid_run_id':
        submission = submission.parent.rename(submission.parent.with_name('invalid run')) / 'submission'
    else:
        image = submission / 'map.pgm'
        image.unlink()
        if invalid == 'symlink_map':
            image.symlink_to(submission / 'targets.csv')
    with pytest.raises(ValueError):
        upload_snapshot(submission, 'team-edge')
    assert not (Path.home() / 'ssh.args').exists()
