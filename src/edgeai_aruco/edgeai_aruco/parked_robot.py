"""Wait for Dopey's map on Edge, run stationary localization and report back."""

import argparse
import fcntl
import json
import math
import os
import signal
import subprocess
import sys
import time
from contextlib import contextmanager, suppress
from datetime import datetime, timezone
from pathlib import Path
from tempfile import TemporaryDirectory

from .parked_edge import fetch_map, send_report, validate_run_id
from .part1_hardware import ROBOTS
from .stage1_upload import validate_ssh_target


PARKED = tuple(robot for robot in ROBOTS if robot != 'robot1')
UTC_FORMAT = '%Y%m%dT%H%M%SZ'


def parse_args(argv=None):
    """Select a parked robot without inheriting the explorer's ROS domain."""
    parser = argparse.ArgumentParser(prog='./start_parked.sh', description=__doc__)
    parser.add_argument('robot_id', choices=PARKED)
    parser.add_argument('--edge-ssh', default=os.getenv('EDGE_SSH'), help='Team SSH alias or user@host')
    parser.add_argument('--odom-frame', default=os.getenv('ODOM_FRAME'))
    parser.add_argument('--base-frame', default=os.getenv('BASE_FRAME'))
    parser.add_argument('--scan-topic', default='/lidar/scan')
    parser.add_argument('--odom-topic', default='/odom')
    parser.add_argument('--min-localization-area', type=float, default=20., help='Minimum known area in square metres')
    parser.add_argument('--run-id', default='current', help='Exact Dopey run ID for a late join or restart')
    parser.add_argument('--output-root', type=Path, default=Path('runs/parked'))
    args = parser.parse_args(argv)
    try:
        validate_ssh_target(args.edge_ssh or '')
        if args.run_id != 'current':
            validate_run_id(args.run_id)
    except ValueError as error:
        parser.error(str(error))
    frames = (args.odom_frame, args.base_frame)
    if len({'map', *frames}) != 3 or any(
            not frame or frame.startswith('/') or any(c.isspace() for c in frame) for frame in frames):
        parser.error('Set distinct measured --odom-frame and --base-frame values without leading slashes')
    if not math.isfinite(args.min_localization_area) or args.min_localization_area < 0:
        parser.error('Minimum known area must be finite and nonnegative')
    return args


@contextmanager
def ssh_connection(edge_ssh):
    """Keep multiplexing private to this process and close its connection on exit."""
    with TemporaryDirectory(prefix='parked-ssh-') as tmp:
        control = Path(tmp) / 'ssh'
        try:
            yield control
        finally:
            if control.is_socket():
                with suppress(OSError, subprocess.TimeoutExpired):
                    subprocess.run(['ssh', '-S', str(control), '-O', 'exit', edge_ssh],
                                   stdin=subprocess.DEVNULL, capture_output=True, timeout=3)


def wait_for_map(args, directory, control):
    """Accept only a run started since this worker was armed, unless explicitly selected."""
    not_before = datetime.now(timezone.utc).strftime(UTC_FORMAT) if args.run_id == 'current' else ''
    print(f'{args.robot_id} waiting on {args.edge_ssh} for Dopey run {args.run_id} {not_before}')
    connected = False
    last_error = None
    while True:
        try:
            result = fetch_map(args.edge_ssh, args.run_id, directory, not_before=not_before, control_path=control)
        except (RuntimeError, OSError) as exc:
            if str(exc) != last_error:
                print(f'Edge unavailable, retrying: {exc}', file=sys.stderr)
                last_error = str(exc)
        else:
            if not connected or last_error:
                print('Connected to Edge')
                connected = True
                last_error = None
            if result is not None:
                run_id, revision = result
                started = datetime.strptime(run_id[:16], UTC_FORMAT).replace(tzinfo=timezone.utc)
                if started.timestamp() > time.time() + 5.:
                    raise ValueError('Run ID is in the future. Check the robot clocks.')
                return run_id, revision
        time.sleep(2. if last_error else 1.)


def launch_localization(args, directory, revision):
    """Launch the local map server, AMCL, scan matcher and observer on this robot only."""
    label, domain = ROBOTS[args.robot_id]
    print(f'{label} starting localization on ROS domain {domain} for {directory.name} ({revision})')
    return subprocess.Popen([
        'ros2', 'launch', 'edgeai_aruco', 'part1_localization.launch.py',
        f'robot_id:={args.robot_id}', f'run_id:={directory.name}', f'map_revision:={revision}',
        f'map_yaml:={directory / "map.yaml"}', f'report_file:={directory / "pose.json"}',
        f'odom_frame:={args.odom_frame}', f'base_frame:={args.base_frame}',
        f'odom_topic:={args.odom_topic}', f'scan_topic:={args.scan_topic}',
        f'min_localization_area:={args.min_localization_area}', 'use_sim_time:=false',
    ], env=dict(os.environ, ROS_DOMAIN_ID=str(domain)), start_new_session=True)


def report_poses(args, directory, revision, process, launched_ns, control):
    """Send only fresh reports and hold any matching Part 2 command for the next stage."""
    latest = directory / 'pose.json'
    pending = directory / 'pending_command.json'
    last_sent = launched_ns
    previous_status = last_error = None
    while process.poll() is None:
        time.sleep(.2)
        try:
            report = json.loads(latest.read_text())
        except FileNotFoundError:
            continue
        stamp = report['reported_ns']
        if not 0 <= time.time_ns() - stamp <= 2_000_000_000:
            pending.unlink(missing_ok=True)
            continue
        if stamp <= last_sent:
            continue
        if (report['run_id'], report['robot_id'], report['map_revision']) != (
                directory.name, args.robot_id, revision):
            raise ValueError('Pose reporter belongs to a different run, robot or map')
        try:
            command = send_report(args.edge_ssh, report, control_path=control)
        except (OSError, RuntimeError) as exc:
            pending.unlink(missing_ok=True)
            if str(exc) != last_error:
                print(f'Pose upload failed, retrying with latest report: {exc}', file=sys.stderr)
                last_error = str(exc)
            time.sleep(1.)
            continue
        last_sent = stamp
        if last_error or report['status'] != previous_status:
            previous_status, last_error = report['status'], None
            print(f'Edge confirmed {args.robot_id} is {previous_status}')
            if previous_status == 'localized':
                print('Waiting for Part 2. Continuing to report without moving.')
        if command is not None and time.time_ns() - stamp <= 2_000_000_000:
            content = json.dumps(command, sort_keys=True) + '\n'
            if not pending.exists() or pending.read_text() != content:
                temporary = pending.with_suffix('.tmp')
                temporary.write_text(content)
                temporary.replace(pending)
                print(f'Part 2 command pending at {pending}. No motion requested by this worker.')
        elif pending.exists():
            pending.unlink()
    raise RuntimeError(f'Localization launch exited with status {process.returncode}')


def stop_localization(process):
    """Shut down only the launch group created by this worker."""
    for sig, timeout in ((signal.SIGINT, 8), (signal.SIGTERM, 3), (signal.SIGKILL, 2)):
        if process.poll() is not None:
            return
        try:
            if sig == signal.SIGINT:
                # ros2 launch forwards SIGINT to each child during graceful shutdown.
                process.send_signal(sig)
            else:
                os.killpg(process.pid, sig)
            process.wait(timeout=timeout)
            return
        except ProcessLookupError:
            return
        except subprocess.TimeoutExpired:
            continue


def run(args):
    """Keep a single localizer attached to one immutable run until shutdown."""
    root = args.output_root.expanduser().resolve() / args.robot_id
    root.mkdir(parents=True, exist_ok=True)
    with (root / '.worker.lock').open('a') as lock, ssh_connection(args.edge_ssh) as control:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise RuntimeError(f'{args.robot_id} already has a parked worker') from exc
        run_id, revision = wait_for_map(args, root, control)
        directory = root / run_id
        (directory / 'pending_command.json').unlink(missing_ok=True)
        launched_ns = time.time_ns()
        process = launch_localization(args, directory, revision)
        try:
            report_poses(args, directory, revision, process, launched_ns, control)
        finally:
            stop_localization(process)
            (directory / 'pending_command.json').unlink(missing_ok=True)


def main(argv=None):
    """Run on a parked robot from the team hardware workspace."""
    args = parse_args(argv)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    try:
        run(args)
    except KeyboardInterrupt:
        print('Parked worker stopped')
    except (OSError, RuntimeError, ValueError) as error:
        sys.exit(f'Parked worker failed: {error}')


if __name__ == '__main__':
    main()
