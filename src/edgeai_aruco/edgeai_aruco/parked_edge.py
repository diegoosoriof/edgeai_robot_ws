"""Exchange a frozen map and parked robot pose reports through the team's SSH account."""

import base64
import json
import math
import re
import shlex
from hashlib import sha256
from pathlib import Path
from tempfile import TemporaryDirectory

import yaml

from .stage1_upload import edge_root, run_ssh


_UTC = r'[0-9]{8}T[0-9]{6}Z'
_RUN_ID = _UTC + r'_[0-9a-f]{8}'

# This small program uses only the Linux Python standard library on Edge.
# The command is fixed. All per-request data travels as JSON on stdin.
_EDGE = r"""
import base64, fcntl, hashlib, json, os, re, sys, tempfile
from pathlib import Path

os.umask(0o077)
raw = sys.stdin.buffer.read()
request = json.loads(raw)
run = request['run_id']
report = request.get('report')
if report is not None:
    if report['robot_id'] not in ('robot2', 'robot3', 'robot4'):
        sys.exit('Only parked robot IDs can send poses')
    if report['run_id'] != run or run == 'current' or report['frame_id'] != 'map':
        sys.exit('Invalid run or frame for pose report')
    if report['status'] == 'localized' and report['stationary'] is not True:
        sys.exit('Parked robot must be stationary')
root = Path(request['root']) if request.get('root') else Path.home() / 'edgeai-stage1'
if run == 'current':
    pointer = root / 'current'
    if not pointer.exists():
        print('null')
        sys.exit()
    run = pointer.read_text().strip()
if not re.fullmatch(RUN_ID, run):
    sys.exit('Invalid run ID on Edge')
directory = root / 'incoming' / run
if report is None and (run[:16] < request['not_before'] or not directory.exists()):
    print('null')
    sys.exit()

manifest = (directory / 'frozen.sha256').read_text().splitlines()
files = {}
for name in ('map.yaml', 'map.pgm'):
    path = directory / 'robot1' / name
    if path.is_symlink() or not path.is_file():
        sys.exit('Missing or invalid ' + name)
    data = path.read_bytes()
    digest = hashlib.sha256(data).hexdigest()
    if digest + '  ' + name not in manifest:
        sys.exit('Frozen checksum mismatch for ' + name)
    files[name] = data
if report is None:
    print(json.dumps({'run_id': run, 'files': {k: base64.b64encode(v).decode() for k, v in files.items()}}))
    sys.exit()

# Check the top-level fields emitted by stage1_export without requiring PyYAML on Edge.
metadata = files['map.yaml'].decode().splitlines()
if 'frame_id: map' not in metadata or 'map_revision: ' + report['map_revision'] not in metadata:
    sys.exit('Pose references a different map on Edge')
poses = directory / 'poses'
poses.mkdir(exist_ok=True)
dest = poses / (report['robot_id'] + '.json')
# Serialize compare-and-replace across SSH sessions, including late retries.
lock = os.open(poses, os.O_RDONLY)
fcntl.flock(lock, fcntl.LOCK_EX)
if dest.exists():
    previous = json.loads(dest.read_bytes())
    if previous != report and previous['reported_ns'] >= report['reported_ns']:
        sys.exit('Stale or conflicting pose report')
with tempfile.TemporaryDirectory(dir=poses, prefix='.pose.') as tmp:
    staged = Path(tmp) / dest.name
    staged.write_text(json.dumps(report, allow_nan=False) + '\n')
    staged.replace(dest)
os.close(lock)
reply = {'receipt': hashlib.sha256(raw).hexdigest()}
if report['status'] == 'localized' and report['stationary'] is True:
    command = directory / 'commands' / dest.name
    try:
        if command.is_file() and not command.is_symlink():
            pending = json.loads(command.read_bytes())
            if (isinstance(pending, dict) and isinstance(pending.get('command_id'), str)
                    and pending['command_id'].strip()
                    and all(pending.get(k) == report[k] for k in ('robot_id', 'run_id', 'map_revision'))):
                json.dumps(pending, allow_nan=False)
                reply['command'] = pending
    except (OSError, ValueError, RecursionError):
        pass  # A missing or malformed command must not interrupt pose updates.
print(json.dumps(reply))
"""
_COMMAND = 'python3 -c ' + shlex.quote(f'RUN_ID = {_RUN_ID!r}\n' + _EDGE)


def validate_run_id(run_id):
    """Only recorder-generated run names may be used as path components."""
    if not isinstance(run_id, str) or not re.fullmatch(_RUN_ID, run_id):
        raise ValueError('Invalid Part 1 run ID')


def _check_map(files):
    try:
        metadata = yaml.safe_load(files['map.yaml'])
    except yaml.YAMLError as exc:
        raise ValueError('Invalid map YAML') from exc
    if (not isinstance(metadata, dict) or metadata.get('frame_id') != 'map'
            or metadata.get('image') != 'map.pgm' or metadata.get('mode') != 'trinary'):
        raise ValueError('Unexpected map frame, image or mode')
    revision = metadata.pop('map_revision', None)
    metadata.pop('freeze_time_s', None)
    if sha256(files['map.pgm'] + yaml.safe_dump(metadata, sort_keys=True).encode()).hexdigest() != revision:
        raise ValueError('Downloaded map revision mismatch')
    return revision


def fetch_map(edge_ssh, run_id, directory, *, not_before='', control_path=None):
    """Return (run ID, revision) after atomic installation, or None while waiting."""
    if run_id != 'current':
        validate_run_id(run_id)
        not_before = ''
    elif not_before and not re.fullmatch(_UTC, not_before):
        raise ValueError('Invalid UTC lower bound')
    request = json.dumps({'run_id': run_id, 'not_before': not_before, 'root': edge_root()}).encode()
    response = json.loads(run_ssh(edge_ssh, _COMMAND, request, control_path=control_path))
    if response is None:
        return None
    try:
        run = response['run_id']
        validate_run_id(run)
        if run_id not in ('current', run) or run[:16] < not_before:
            raise ValueError('Edge returned the wrong run')
        files = {name: base64.b64decode(response['files'][name], validate=True) for name in ('map.yaml', 'map.pgm')}
    except (TypeError, KeyError) as exc:
        raise ValueError('Malformed Edge map response') from exc
    revision = _check_map(files)
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    dest = directory / run
    if dest.exists():
        if dest.is_symlink() or any((dest / k).is_symlink() or (dest / k).read_bytes() != v for k, v in files.items()):
            raise ValueError('Local map conflicts with the frozen run')
    else:
        with TemporaryDirectory(dir=directory, prefix='.map.') as tmp:
            staged = Path(tmp) / run
            staged.mkdir()
            for name, data in files.items():
                (staged / name).write_bytes(data)
            staged.rename(dest)
    return run, revision


def _validate_report(report):
    if not isinstance(report, dict):
        raise ValueError('Expected a parked robot report')
    validate_run_id(report.get('run_id'))
    revision = report.get('map_revision')
    if (report.get('robot_id') not in ('robot2', 'robot3', 'robot4') or report.get('frame_id') != 'map'
            or not isinstance(revision, str) or not re.fullmatch('[a-f0-9]{64}', revision)):
        raise ValueError('Invalid parked robot or map identity')
    status = report.get('status')
    if (status not in ('localized', 'unlocalized', 'unavailable') or type(report.get('stationary')) is not bool
            or (status == 'localized' and not report['stationary'])):
        raise ValueError('Invalid parked robot status')
    stamp, reported = report.get('stamp_ns'), report.get('reported_ns')
    if 'stamp_ns' not in report or type(reported) is not int or reported <= 0:
        raise ValueError('Invalid report timestamp')
    if stamp is None:
        if status == 'localized':
            raise ValueError('Missing localization timestamp')
    elif type(stamp) is not int or not 0 < stamp <= reported:
        raise ValueError('Invalid observation timestamp')
    for key in ('x', 'y', 'yaw'):
        value = report.get(key)
        valid = type(value) in (float, int) and math.isfinite(value) if status == 'localized' else value is None
        if key not in report or not valid:
            raise ValueError('Invalid parked pose')


def send_report(edge_ssh, report, *, control_path=None):
    """Report a pose and return an optional matching pending command without acting on it."""
    _validate_report(report)
    request = json.dumps({'run_id': report['run_id'], 'report': report, 'root': edge_root()}, allow_nan=False).encode()
    try:
        response = json.loads(run_ssh(edge_ssh, _COMMAND, request, control_path=control_path))
    except ValueError as exc:
        raise RuntimeError('Invalid Edge receipt for pose report') from exc
    if not isinstance(response, dict) or response.get('receipt') != sha256(request).hexdigest():
        raise RuntimeError('Missing Edge receipt for pose report')
    pending = response.get('command')
    if (isinstance(pending, dict) and isinstance(pending.get('command_id'), str)
            and pending['command_id'].strip() and report['status'] == 'localized' and report['stationary']
            and all(pending.get(k) == report[k] for k in ('robot_id', 'run_id', 'map_revision'))):
        return pending
    return None
