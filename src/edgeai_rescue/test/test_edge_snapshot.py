"""Rehearse the Dopey archive and three pose reports in a temporary Edge home."""

import json
import tarfile
from concurrent.futures import ThreadPoolExecutor
from hashlib import sha256
from io import BytesIO
from types import SimpleNamespace

from edgeai_aruco.stage1_export import export_stage1
from edgeai_aruco.stage1_upload import snapshot_archive

from edgeai_rescue.edge_snapshot import freeze, status
from edgeai_rescue.stage1_handoff import read_stage1

import pytest

import yaml


RUN = '20261212T181313Z_cae08c9c'
START = 1_797_099_193_234_567_891
NOW = START + 15_000_000_000


@pytest.fixture
def edge(tmp_path):
    """Unpack the actual single-robot upload and simulate parked_edge's pose JSON."""
    run = tmp_path / 'dopey' / RUN
    run.mkdir(parents=True)
    origin = SimpleNamespace(orientation=SimpleNamespace(x=0., y=0., z=0., w=1.),
                             position=SimpleNamespace(x=0., y=0.))
    grid = SimpleNamespace(header=SimpleNamespace(frame_id='map'), data=[0, 100, -1, 0],
                           info=SimpleNamespace(width=2, height=2, resolution=.05, origin=origin))
    robot = {'robot_id': 'robot1', 'x': 0., 'y': 0., 'yaw': 0., 'status': 'localized', 'stamp_s': 4.8}
    target = {'target_id': 'C1', 'marker_id': 10, 'type': 'cooperative_rescue', 'x': .1, 'y': .1,
              'robots_required': 2, 'stamp_s': 3.}
    bundle = export_stage1(run / 'submission', grid, 5., [target], [robot],
                           organizer_transform={'frame_id': 'world', 'pose': [0., 1., 2.]})
    (run / 'timing_summary.json').write_text(json.dumps({'started_ns': START}))
    root = tmp_path / 'edgeai-stage1'
    inbox = root / 'incoming' / RUN
    (inbox / 'poses').mkdir(parents=True)
    with tarfile.open(fileobj=BytesIO(snapshot_archive(bundle))) as archive:
        archive.extractall(inbox, filter='data')
    (root / 'current').write_text(RUN + '\n')
    revision = yaml.safe_load((bundle / 'map.yaml').read_text())['map_revision']
    for i in range(2, 5):
        report = {'robot_id': f'robot{i}', 'run_id': RUN, 'map_revision': revision, 'frame_id': 'map',
                  'status': 'localized', 'x': .01 * i, 'y': .01, 'yaw': .2, 'stationary': True,
                  'stamp_ns': NOW - 200_000_000, 'reported_ns': NOW - 100_000_000}
        (inbox / 'poses' / f'robot{i}.json').write_text(json.dumps(report))
    return root


def test_wait_for_new_run_and_reject_invalid_names(tmp_path):
    """Distinguish a missing map from a broken run identifier."""
    assert status(tmp_path)['run_id'] is None
    with pytest.raises(ValueError, match='Waiting'):
        freeze(tmp_path, allow_incomplete=True)
    (tmp_path / 'current').write_text('../old')
    with pytest.raises(ValueError, match='run ID'):
        status(tmp_path)
    with pytest.raises(ValueError, match='run ID'):
        freeze(tmp_path, '/tmp')


def test_whole_handoff_is_consistent_and_idempotent(edge):
    """Publish exactly once even when two operators finish the same run together."""
    original = edge / 'incoming' / RUN / 'robot1'
    before = {p.name: p.read_bytes() for p in original.iterdir()}
    preview = status(edge, now_ns=NOW)
    assert preview['ready'] and not preview['frozen'] and not (edge / 'runs').exists()
    assert preview['run_id'] == RUN
    with ThreadPoolExecutor(max_workers=3) as pool:
        finals = list(pool.map(lambda _: freeze(edge, now_ns=NOW), range(3)))
    bundle = edge / 'runs' / RUN / 'submission'
    assert finals == [bundle] * 3 and list(bundle.parent.parent.iterdir()) == [bundle.parent]
    assert {p.name for p in bundle.iterdir()} == set(before)
    assert {p.name: p.read_bytes() for p in original.iterdir()} == before
    for name in ('map.pgm', 'targets.csv'):
        assert (bundle / name).read_bytes() == before[name]
    _, handoff = read_stage1(bundle)
    assert handoff['freeze_time_s'] == 15.
    assert handoff['organizer_transform'] == {'frame_id': 'world', 'pose': [0., 1., 2.]}
    assert handoff['map_revision'] == yaml.safe_load(before['map.yaml'])['map_revision']
    assert handoff['robots']['robot1']['stamp_s'] == 4.8
    assert handoff['robots']['robot2']['stamp_s'] == 14.8
    assert handoff['robots']['robot4']['pose'] == {'x': .04, 'y': .01, 'yaw': .2}
    assert handoff['targets']['C1']['robots_required'] == 2
    (edge / 'current').write_text('20261212T181314Z_aabbccdd')
    (original / 'map.pgm').write_bytes(b'damaged later')
    assert freeze(edge, RUN, now_ns=NOW + 9_000_000_000) == bundle
    assert status(edge, RUN) == dict(preview, frozen=True)
    (bundle / 'targets.csv').write_bytes(b'tampered')
    with pytest.raises(ValueError, match='Checksum'):
        freeze(edge, RUN)


@pytest.mark.parametrize('bad', [
    {'run_id': '20261212T181314Z_aabbccdd'}, {'robot_id': 'robot4'}, {'frame_id': 'odom'},
    {'map_revision': 'a' * 64}, {'stationary': False}, {'stationary': 1}, {'status': 'unknown'},
    {'x': True}, {'yaw': float('nan')}, {'y': '0.5'}, {'stamp_ns': NOW - 3_000_000_001},
    {'reported_ns': NOW - 3_000_000_001}, {'stamp_ns': NOW}, {'reported_ns': NOW + 1}, {'stamp_ns': None},
])
def test_invalid_pose_cannot_satisfy_readiness(edge, bad):
    """Fail closed on identity, stationarity, timing and coordinate errors."""
    path = edge / 'incoming' / RUN / 'poses' / 'robot3.json'
    path.write_text(json.dumps(dict(json.loads(path.read_bytes()), **bad)))
    preview = status(edge, now_ns=NOW)
    assert not preview['ready']
    robot = preview['robots']['robot3']
    assert robot['status'] == 'unavailable' and robot['pose'] is None and robot['reason']
    with pytest.raises(ValueError, match='robot3'):
        freeze(edge, now_ns=NOW)
    assert not (edge / 'runs' / RUN).exists()


def test_deadline_preserves_unknowns_and_cannot_be_repaired_later(edge):
    """Retain the original statuses and blank unknown coordinates after the cutoff."""
    poses = edge / 'incoming' / RUN / 'poses'
    old = {p: p.read_bytes() for p in poses.iterdir()}
    (poses / 'robot2.json').unlink()
    path = poses / 'robot3.json'
    path.write_text(json.dumps(dict(json.loads(old[path]), status='unlocalized', x=None, y=None, yaw=None)))
    (poses / 'robot4.json').write_text('{')
    bundle = freeze(edge, allow_incomplete=True, now_ns=NOW)
    _, handoff = read_stage1(bundle)
    robots = handoff['robots']
    assert robots['robot2'] == robots['robot4'] == {'status': 'unavailable', 'pose': None, 'stamp_s': None}
    assert robots['robot3'] == {'status': 'unlocalized', 'pose': None, 'stamp_s': 14.8}
    for path, data in old.items():
        path.write_bytes(data)
    assert status(edge, now_ns=NOW)['frozen']
    assert not status(edge, now_ns=NOW)['ready']
    with pytest.raises(ValueError, match='frozen'):
        freeze(edge, now_ns=NOW)
    assert freeze(edge, now_ns=NOW, allow_incomplete=True) == bundle
    assert read_stage1(bundle)[1] == handoff


@pytest.mark.parametrize('file', ['robot1/map.pgm', 'robot1/map.yaml', 'robot1/robots.csv',
                                  'robot1/targets.csv', 'started_ns'])
def test_fail_closed_on_damaged_upload(edge, file):
    """Check all five incoming hashes before using any part of Dopey's input."""
    (edge / 'incoming' / RUN / file).write_bytes(b'damaged')
    with pytest.raises(ValueError, match='Checksum'):
        freeze(edge, allow_incomplete=True, now_ns=NOW)
    assert not (edge / 'runs' / RUN).exists()


def test_reject_inconsistent_timing_even_at_deadline(edge):
    """Neither missing start times nor post-map Dopey observations can be repaired."""
    incoming = edge / 'incoming' / RUN
    with pytest.raises(ValueError, match='clocks'):
        freeze(edge, allow_incomplete=True, now_ns=START + 1_000_000_000)
    robots = incoming / 'robot1' / 'robots.csv'
    data = robots.read_bytes()
    robots.write_bytes(data.replace(b',4.8,', b',6.8,'))
    manifest = incoming / 'frozen.sha256'
    manifest.write_text(manifest.read_text().replace(sha256(data).hexdigest(), sha256(robots.read_bytes()).hexdigest()))
    with pytest.raises(ValueError, match='Dopey pose'):
        freeze(edge, allow_incomplete=True, now_ns=NOW)
    (incoming / 'started_ns').unlink()
    with pytest.raises(ValueError, match='started_ns'):
        freeze(edge, allow_incomplete=True, now_ns=NOW)
