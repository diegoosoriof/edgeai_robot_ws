"""Collect parked robot reports on Edge and freeze one immutable Stage 1 handoff."""

from __future__ import annotations

import csv
import json
import math
import re
import time
from hashlib import sha256
from pathlib import Path
from tempfile import TemporaryDirectory

import yaml

from .stage1_handoff import finite, read_stage1


_FILES = ('map.pgm', 'map.yaml', 'targets.csv', 'robots.csv')
_ROBOTS = ('robot1', 'robot2', 'robot3', 'robot4')
_FIELDS = ('robot_id', 'x', 'y', 'yaw', 'status', 'stamp_s', 'frame_id', 'map_revision')
_FRESH_NS = 3_000_000_000


class WaitingForLocalization(ValueError):
    """The snapshot is valid but some robots have yet to localize."""


def _resolve(root, run_id):
    if run_id is None:
        try:
            run_id = (root / 'current').read_text().strip()
        except FileNotFoundError:
            return None
    if not isinstance(run_id, str) or not re.fullmatch(r'[0-9]{8}T[0-9]{6}Z_[0-9a-f]{8}', run_id):
        raise ValueError('Invalid Part 1 run ID')
    return run_id


def _manifest(files):
    return ''.join(f'{sha256(data).hexdigest()}  {name}\n' for name, data in files.items())


def _checked_files(directory, names):
    """Hash only known inputs. Never open a path supplied by a manifest."""
    data = {}
    for name in names:
        path = directory / name
        if path.is_symlink() or not path.is_file():
            raise ValueError(f'Missing or invalid snapshot file {name}')
        data[name] = path.read_bytes()
    received = (directory.parent / 'frozen.sha256').read_text().splitlines()
    if sorted(_manifest(data).splitlines()) != sorted(received):
        raise ValueError(f'Checksum mismatch for {directory}')
    return data


def _parked_row(incoming, name, revision, started, mapped, now):
    """Keep the freshest reported state. Invalid observations contribute no coordinates."""
    blank = {'robot_id': name, 'frame_id': 'map', 'map_revision': revision, 'status': 'unavailable',
             'stamp_s': '', 'x': '', 'y': '', 'yaw': ''}
    path = incoming / 'poses' / (name + '.json')
    try:
        if path.is_symlink() or (path.exists() and not path.is_file()):
            raise ValueError('Invalid report path')
        report = json.loads(path.read_bytes())
        if (not isinstance(report, dict) or report.get('run_id') != incoming.name
                or any(report.get(k) != blank[k] for k in ('robot_id', 'frame_id', 'map_revision'))):
            raise ValueError('Mismatched run, robot or map')
        state = report.get('status')
        if state not in ('localized', 'unlocalized', 'unavailable') or type(report.get('stationary')) is not bool:
            raise ValueError('Invalid robot status')
        reported, stamp = report['reported_ns'], report['stamp_ns']
        earliest = max(mapped, now - _FRESH_NS)
        if type(reported) is not int or not earliest <= reported <= now:
            raise ValueError('Stale or future report')
        if stamp is None and state == 'unavailable':
            return blank, None
        if type(stamp) is not int or not earliest <= stamp <= reported:
            raise ValueError('Stale or invalid observation')
        row = dict(blank, status=state, stamp_s=(stamp - started) / 1e9)
        if state == 'localized':
            if not report['stationary']:
                raise ValueError('Robot is moving')
            for axis in ('x', 'y', 'yaw'):
                value = report[axis]
                if type(value) not in (int, float) or not math.isfinite(value):
                    raise ValueError('Invalid pose')
                row[axis] = value
        return row, None
    except FileNotFoundError:
        return blank, 'Waiting for a report'
    except (KeyError, ValueError, OverflowError, RecursionError) as error:
        return blank, str(error)


def _summary(run_id, handoff, frozen):
    robots = handoff['robots']
    if set(robots) != set(_ROBOTS):
        raise ValueError('Expected robots 1 to 4')
    ready = all(row['status'] == 'localized' for row in robots.values())
    return dict(handoff, run_id=run_id, frozen=frozen, ready=ready)


def _assemble(incoming, bundle, now_ns):
    """Build and validate a private candidate without editing Dopey's submission."""
    if not (incoming / 'started_ns').is_file():
        raise ValueError('Missing started_ns. Use a Dopey upload with the exact Stage 1 start time.')
    data = _checked_files(incoming / 'robot1', (*_FILES, '../started_ns'))
    started = int(data.pop('../started_ns'))
    metadata = yaml.safe_load(data['map.yaml'])
    elapsed = finite(metadata['freeze_time_s'])
    mapped = started + round(elapsed * 1e9)
    now = time.time_ns() if now_ns is None else now_ns
    if started <= 0 or elapsed < 0 or now < mapped:
        raise ValueError('Invalid Stage 1 time range. Check robot and Edge clocks.')
    if metadata['frame_id'] != 'map':
        raise ValueError('Expected the map frame')
    # freeze_time_s is excluded from the revision. Keep the map, transform,
    # targets and stopped robot1 observation unchanged as the other poses arrive.
    metadata['freeze_time_s'] = (now - started) / 1e9
    bundle.mkdir()
    (bundle / 'map.yaml').write_text(yaml.safe_dump(metadata, sort_keys=False))
    for name in ('map.pgm', 'targets.csv'):
        (bundle / name).write_bytes(data[name])
    source = csv.DictReader(data['robots.csv'].decode().splitlines())
    dopey = list(source)
    if (len(dopey) != 1 or dopey[0].get('robot_id') != 'robot1'
            or len(source.fieldnames) != len(_FIELDS) or set(dopey[0]) != set(_FIELDS)):
        raise ValueError('Expected exactly one robot1 row in Dopey upload')
    reasons = {}
    with (bundle / 'robots.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=_FIELDS)
        writer.writeheader()
        writer.writerow(dopey[0])
        for robot in _ROBOTS[1:]:
            row, reason = _parked_row(incoming, robot, metadata['map_revision'], started, mapped, now)
            writer.writerow(row)
            if reason:
                reasons[robot] = reason
    _, handoff = read_stage1(bundle)
    # Dopey's original recording has its own, earlier cutoff.
    stamp = handoff['robots']['robot1']['stamp_s']
    if stamp is not None and not 0 <= elapsed - stamp <= _FRESH_NS / 1e9:
        raise ValueError('Dopey pose is outside the freshness window at map freeze')
    if any(target['stamp_s'] > elapsed for target in handoff['targets'].values()):
        raise ValueError('Target recorded after map freeze')
    for robot, reason in reasons.items():
        handoff['robots'][robot]['reason'] = reason
    return _summary(incoming.name, handoff, frozen=False)


def read_frozen(bundle: Path) -> dict:
    """Verify all four files against the frozen manifest and return the validated handoff."""
    _checked_files(bundle, _FILES)
    return _summary(bundle.parent.name, read_stage1(bundle)[1], frozen=True)


def status(root: Path, run_id: str | None = None, *, now_ns: int | None = None) -> dict:
    """Report the frozen result if present, otherwise preview the current four rows."""
    run_id = _resolve(root, run_id)
    if run_id is None:
        return {'run_id': None, 'ready': False, 'frozen': False, 'robots': {}}
    result = root / 'runs' / run_id
    if result.exists():
        return read_frozen(result / 'submission')
    with TemporaryDirectory(prefix='edge-preview-') as tmp:
        return _assemble(root / 'incoming' / run_id, Path(tmp) / 'submission', now_ns)


def freeze(root: Path, run_id: str | None = None, *, allow_incomplete: bool = False,
           now_ns: int | None = None) -> Path:
    """Publish once. At the deadline allow missing reports as explicit unavailable rows."""
    run_id = _resolve(root, run_id)
    if run_id is None:
        raise ValueError('Waiting for Dopey to upload a map')
    result = root / 'runs' / run_id
    final = result / 'submission'
    if not result.exists():
        result.parent.mkdir(parents=True, exist_ok=True)
        with TemporaryDirectory(prefix='.freeze-', dir=result.parent) as tmp:
            stage = Path(tmp) / run_id
            stage.mkdir(mode=0o700)
            bundle = stage / 'submission'
            preview = _assemble(root / 'incoming' / run_id, bundle, now_ns)
            if not preview['ready'] and not allow_incomplete:
                missing = [k for k, row in preview['robots'].items() if row['status'] != 'localized']
                raise WaitingForLocalization(f'Waiting for localization from {", ".join(missing)}')
            hashes = _manifest({name: (bundle / name).read_bytes() for name in _FILES})
            (stage / 'frozen.sha256').write_text(hashes)
            try:
                stage.rename(result)
            except OSError:
                if not final.is_dir():
                    raise
                # Another freezer won the rename. Validate its immutable result below.
    if not read_frozen(final)['ready'] and not allow_incomplete:
        raise ValueError('The frozen run has incomplete localization')
    return final
