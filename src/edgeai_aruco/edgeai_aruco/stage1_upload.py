"""Send Robot 1's frozen exploration data to the team account on Edge."""

import csv
import json
import os
import re
import subprocess
import tarfile
from hashlib import sha256
from io import BytesIO


FILES = ('map.pgm', 'map.yaml', 'targets.csv', 'robots.csv')
SSH_TIMEOUT = 15

# SSH runs this command on Edge. Only the validated run ID varies. The hidden
# directory and destination are on the same filesystem for atomic publication.
RECEIVE = r"""
set -eu
umask 077
root=${root:-"$HOME/edgeai-stage1"}
inbox="$root/incoming"
mkdir -p "$inbox"
stage=$(mktemp -d "$inbox/.upload.XXXXXXXX")
trap 'rm -rf -- "$stage"' EXIT
# Some Edge containers cannot open nested paths with system tar. Write only
# the expected regular files ourselves, without archive-supplied permissions.
python3 -c '
import shutil, sys, tarfile
from pathlib import Path
out = Path(sys.argv[1])
(out / "robot1").mkdir()
required = {"robot1/map.pgm", "robot1/map.yaml", "robot1/robots.csv", "robot1/targets.csv", "frozen.sha256"}
allowed = required | {"started_ns"}
with tarfile.open(fileobj=sys.stdin.buffer, mode="r|") as archive:
    for member in archive:
        if member.name not in allowed or not member.isreg():
            sys.exit("Unexpected upload entry: " + member.name)
        allowed.remove(member.name)
        with archive.extractfile(member) as src, (out / member.name).open("xb") as dst:
            shutil.copyfileobj(src, dst)
if required & allowed:
    sys.exit("Incomplete Robot 1 upload")
' "$stage"
(cd "$stage/robot1" && sha256sum -c ../frozen.sha256)
dest="$inbox/$run"
mv -Tn -- "$stage" "$dest" || [ -d "$dest" ]
if [ -d "$stage" ]; then
    # A previous upload may have succeeded before its acknowledgement was lost.
    cmp -s "$stage/frozen.sha256" "$dest/frozen.sha256" || {
        echo "Different snapshot already exists for $run" >&2
        exit 1
    }
    (cd "$dest/robot1" && sha256sum -c ../frozen.sha256)
fi
# Publish a complete run only. A late retry must not roll the fleet back.
(
    flock -x 9
    current="$root/current"
    if [ ! -e "$current" ] || [ "$(cat "$current")" \< "$run" ]; then
        next=$(mktemp "$current.XXXXXXXX")
        printf '%s\n' "$run" > "$next"
        mv -Tf -- "$next" "$current"
    fi
) 9>"$root/.publish.lock"
echo "Received $run"
"""


def edge_root():
    """Use the team account's home by default or an explicit shared absolute data directory."""
    root = os.environ.get('EDGEAI_EDGE_ROOT', '')
    if root and (not re.fullmatch(r'(/[a-zA-Z0-9._-]+)+', root) or {'.', '..'}.intersection(root.split('/'))):
        raise ValueError('EDGEAI_EDGE_ROOT must be an absolute team directory without spaces or traversal')
    return root


def validate_ssh_target(target):
    """Accept an SSH host or alias, optionally prefixed by a username."""
    if not re.fullmatch(r'(?:\w[\w.-]*@)?\w[\w.-]*', target, re.ASCII):
        raise ValueError('edge_ssh must be an SSH alias or user@host. Configure the port in SSH config.')
    if os.getenv('EDGEAI_SSH_CONTROL') and os.getenv('EDGEAI_SSH_TARGET') != target:
        # OpenSSH uses the master socket's destination even when the caller
        # passed a different hostname. Check the original login before reuse.
        raise ValueError('edge_ssh must match the exact edge_session.sh login')


def _pin(path, content):
    """Keep local checksums and hardware start time fixed across retries."""
    try:
        with path.open('xb') as stream:
            stream.write(content)
    except FileExistsError:
        if path.is_symlink() or not path.is_file() or path.read_bytes() != content:
            raise RuntimeError('Frozen exploration files changed. Refusing to upload.')


def snapshot_archive(submission):
    """Pin the hashes on the first attempt, including when SSH is unavailable."""
    data = {}
    for name in FILES:
        path = submission / name
        if path.is_symlink() or not path.is_file():
            raise ValueError(f'Expected a regular file: {path}')
        data[name] = path.read_bytes()
    rows = list(csv.DictReader(data['robots.csv'].decode().splitlines()))
    if len(rows) != 1 or rows[0].get('robot_id') != 'robot1':
        raise ValueError('Edge upload requires a single robot1 record')
    entries = {f'robot1/{name}': content for name, content in data.items()}
    # Older recordings lack an exact hardware epoch. Do not infer one from
    # rounded seconds or the run name. Only this integer leaves the summary.
    summary = submission.parent / 'timing_summary.json'
    if summary.exists():
        report = json.loads(summary.read_bytes())
        if not isinstance(report, dict):
            raise ValueError('Invalid timing summary')
        if 'started_ns' in report:
            start = report['started_ns']
            if type(start) is not int or start <= 0:
                raise ValueError('Invalid hardware started_ns')
            epoch = f'{start}\n'.encode()
            _pin(submission.parent / 'started_ns', epoch)
            entries['started_ns'] = data['../started_ns'] = epoch
    manifest = ''.join(f'{sha256(content).hexdigest()}  {name}\n' for name, content in data.items()).encode()
    _pin(submission.parent / 'frozen.sha256', manifest)
    entries['frozen.sha256'] = manifest

    output = BytesIO()
    with tarfile.open(fileobj=output, mode='w') as archive:
        for name, content in entries.items():
            info = tarfile.TarInfo(name)
            info.size, info.mode = len(content), 0o600
            archive.addfile(info, BytesIO(content))
    return output.getvalue()


def ssh_arguments(edge_ssh, command, *, control_path=None):
    """Keep the one-shot transfers and the Part 2 stream on the same verified login."""
    validate_ssh_target(edge_ssh)
    args = [
        'ssh', '-T', '-o', 'BatchMode=yes', '-o', 'StrictHostKeyChecking=yes',
        '-o', 'ConnectTimeout=5', '-o', 'ClearAllForwardings=yes', '-o', 'ForwardAgent=no',
        '-o', 'ForwardX11=no',
    ]
    if session := os.getenv('EDGEAI_SSH_CONTROL'):
        # The interactive wrapper owns this connection and closes it on exit.
        # Disable the OpenSSH fallback connection if the master disappears.
        args.extend(['-S', session, '-o', 'ControlMaster=no', '-o', 'ProxyCommand=false'])
    elif control_path:
        # A parked worker polls once per second. Reuse its own connection.
        args.extend(['-S', str(control_path), '-o', 'ControlMaster=auto', '-o', 'ControlPersist=10s'])
    args.extend([edge_ssh, command])
    return args


def run_ssh(edge_ssh, command, data=b'', *, control_path=None):
    """Run a bounded, noninteractive team SSH command and return its stdout."""
    args = ssh_arguments(edge_ssh, command, control_path=control_path)
    try:
        result = subprocess.run(args, input=data, capture_output=True, timeout=SSH_TIMEOUT)
    except subprocess.TimeoutExpired as exc:
        raise RuntimeError(f'No SSH confirmation within {SSH_TIMEOUT} seconds') from exc
    if result.returncode:
        error = result.stderr.decode(errors='replace').strip()
        raise RuntimeError(error or f'SSH exited with status {result.returncode}')
    return result.stdout


def upload_snapshot(submission, edge_ssh):
    """Return a receipt only after Edge verifies and publishes the snapshot."""
    validate_ssh_target(edge_ssh)
    run = submission.parent.name
    if not re.fullmatch(r'[0-9]{8}T[0-9]{6}Z_[0-9a-f]{8}', run):
        raise ValueError('Invalid Part 1 run ID')
    root = edge_root()
    receipt = run_ssh(edge_ssh, f'run={run}\nroot={root}\n{RECEIVE}', snapshot_archive(submission))
    if f'Received {run}'.encode() not in receipt.splitlines():
        raise RuntimeError('Missing Edge receipt for this run')
    return f'{edge_ssh}:{root or "edgeai-stage1"}/incoming/{run}/robot1'
