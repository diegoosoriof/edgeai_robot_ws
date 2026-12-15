"""Fetch the final four-robot handoff from Edge and launch one disarmed robot."""

import argparse
import fcntl
import os
import shlex
import sys
import tarfile
from io import BytesIO
from pathlib import Path
from tempfile import TemporaryDirectory

from edgeai_aruco.parked_edge import validate_run_id
from edgeai_aruco.part1_hardware import ROBOTS
from edgeai_aruco.stage1_upload import edge_root, run_ssh, validate_ssh_target

import yaml

from .edge_snapshot import status


FILES = ('frozen.sha256', 'submission/map.yaml', 'submission/map.pgm',
         'submission/robots.csv', 'submission/targets.csv')

# Edge only needs the Python standard library to send the same archive format.
_PACK = """import sys, tarfile
with tarfile.open(fileobj=sys.stdout.buffer, mode="w|") as archive:
    for name in sys.argv[1:]:
        archive.add(name, recursive=False)
"""


def download(edge, run, cache):
    """Check all four frozen hashes and identities before publishing files or starting Nav2."""
    validate_run_id(run)
    root = edge_root() or '$HOME/edgeai-stage1'
    command = f'cd "{root}/runs/{run}" && python3 -c {shlex.quote(_PACK)} {" ".join(FILES)}'
    data = run_ssh(edge, command)
    dest = cache / 'runs' / run
    dest.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=dest.parent) as tmp:
        temp = Path(tmp)
        stage = temp / 'runs' / run
        (stage / 'submission').mkdir(parents=True)
        with tarfile.open(fileobj=BytesIO(data), mode='r:') as archive:
            if sorted(archive.getnames()) != sorted(FILES):
                raise ValueError('Unexpected files in the frozen handoff')
            for entry in archive:
                if not entry.isreg():
                    raise ValueError('Expected regular files in the frozen handoff')
                (stage / entry.name).write_bytes(archive.extractfile(entry).read())
        frozen = status(temp, run)
        if not frozen['frozen'] or not frozen['ready'] or frozen['frame_id'] != 'map':
            raise ValueError('Part 2 requires all four robots localized on the frozen map')
        if dest.exists():
            if (dest.is_symlink() or (dest / 'submission').is_symlink()
                    or any((dest / k).is_symlink() or (dest / k).read_bytes() != (stage / k).read_bytes()
                           for k in FILES)):
                raise ValueError('Different files already cached for this run')
        else:
            stage.rename(dest)
    return dest / 'submission/map.yaml', frozen['map_revision']


def main(argv=None):
    """Select the fixed hardware domain without changing the existing simulator launcher."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('robot_id', choices=ROBOTS)
    parser.add_argument('--run-id', required=True, help='Exact frozen Dopey run ID')
    parser.add_argument('--edge-ssh', default=os.getenv('EDGE_SSH'))
    parser.add_argument('--base-frame', default=os.getenv('BASE_FRAME'))
    parser.add_argument('--odom-frame', default=os.getenv('ODOM_FRAME'))
    parser.add_argument('--scan-topic', default='/lidar/scan')
    parser.add_argument('--odom-topic', default='/odom')
    parser.add_argument('--cmd-vel-topic', default='/cmd_vel')
    args = parser.parse_args(argv)
    if not args.base_frame or not args.odom_frame:
        parser.error('Set the measured BASE_FRAME and ODOM_FRAME on this robot')
    name, domain = ROBOTS[args.robot_id]
    os.umask(0o077)
    try:
        validate_ssh_target(args.edge_ssh or '')
        cache = Path('runs/part2_hardware').resolve() / args.robot_id
        cache.mkdir(parents=True, exist_ok=True)
        lock = (cache / '.worker.lock').open('a')
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            sys.exit(f'A Part 2 launcher is already running on {name}')
        os.set_inheritable(lock.fileno(), True)  # Hold through exec of the ROS launch process.
        path, revision = download(args.edge_ssh, args.run_id, cache)
    except (OSError, KeyError, TypeError, RuntimeError, ValueError, tarfile.TarError, yaml.YAMLError) as exc:
        sys.exit(f'Cannot verify the frozen run on Edge: {exc}')
    print(f'{name} starting disarmed on domain {domain} with {path}', flush=True)
    os.environ['ROS_DOMAIN_ID'] = str(domain)
    launch = dict(vars(args), map_yaml=path, map_revision=revision)
    os.execvp('ros2', ['ros2', 'launch', 'edgeai_rescue', 'part2_robot.launch.py',
                       *(f'{key}:={value}' for key, value in launch.items())])


if __name__ == '__main__':
    main()
