#!/usr/bin/env python3
"""Run seeded four-robot Gazebo rescues serially and save results after every trial."""
import argparse
from datetime import datetime, timezone
from itertools import combinations
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time
import uuid

import yaml

from edgeai_rescue.geometry import Pose2D, polygon_at, polygons_overlap
from edgeai_rescue.robot_model import describe_robot


WORKSPACE = Path(__file__).resolve().parents[1]


def records(path):
    if path.exists():
        for line in path.read_text().splitlines():
            yield json.loads(line)


def assess(run, footprint, terminal):
    """Require independent confirmation of both rescues and valid pose samples."""
    config = yaml.safe_load((run/'mission_config.yaml').read_text())
    names = set(config['robots'])
    confirmed, first_poses, overlap_pairs = set(), {}, set()
    duration, samples = 0., 0
    for report in records(run/'verification.jsonl'):
        duration = report['time']
        confirmed.update(name for name, check in report['targets'].items() if check['completed']
                         and check['held_seconds'] >= config['targets'][name]['hold_seconds'])
        if set(report['poses']) != names or not all(report['localized'].get(n) for n in names):
            continue
        if not first_poses:
            first_poses = report['poses']
        poses = {name: Pose2D(p['x'], p['y'], p['yaw']) for name, p in report['poses'].items()}
        bodies = {name: polygon_at(p, footprint) for name, p in poses.items()}
        for first, second in combinations(sorted(names), 2):
            a, b = poses[first], poses[second]
            close = math.hypot(a.x - b.x, a.y - b.y) < 1.
            if close and polygons_overlap(bodies[first], bodies[second]):
                overlap_pairs.add((first, second))
        samples += 1
    starts_match = len(names) == 4 and bool(first_poses) and all(
        math.hypot(first_poses[name]['x'] - start['x'], first_poses[name]['y'] - start['y']) < .15
        and abs(math.remainder(first_poses[name]['yaw'] - start['yaw'], math.tau)) < .25
        for name, start in config['robots'].items()
    )
    yielded = {n for report in records(run/'traffic_events.jsonl')
               for n, status in report['robots'].items() if status['state'] == 'yielding'}
    file = next(run.glob('executor_summary_*.json'), None)
    mission = json.loads(file.read_text()) if file else {}
    tasks = mission.get('tasks', {})
    completed = {t['target'] for t in tasks.values() if t['state'] == 'COMPLETED'}
    passed = (mission.get('state') == 'COMPLETED' and completed == confirmed == {'S1', 'C1'}
              and starts_match and not overlap_pairs)
    reason = mission.get('reason') or terminal
    if completed != confirmed:
        reason += f' / executor and verifier differ: {sorted(completed)} vs {sorted(confirmed)}'
    if not starts_match:
        reason += ' / four localized starts not confirmed'
    if overlap_pairs:
        reason += ' / overlapping estimated footprints'
    return dict(passed=passed, reason=reason, verified=sorted(confirmed), sim_seconds=round(duration, 2),
                localized_samples=samples, starts_match=starts_match, yielded=sorted(yielded),
                overlap_pairs=sorted(overlap_pairs), participants={k: v['participants'] for k, v in tasks.items()})


def run_trial(folder, seed, timeout, domain, footprint):
    folder.mkdir()
    command = [str(WORKSPACE/'start_part2.sh'), f'scenario_seed:={seed}', 'num_robots:=4',
               'enable_rviz:=false', f'evidence_dir:={folder}']
    started = time.monotonic()
    with (folder/'launch.log').open('w') as log:
        process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
                                   env={**os.environ, 'ROS_DOMAIN_ID': str(domain)})
        reason = 'wall timeout'
        try:
            while time.monotonic()-started < timeout:
                if next(folder.glob('run_*/executor_summary_*.json'), None):
                    reason = 'mission finished'
                    break
                if process.poll() is not None:
                    reason = f'launch exited ({process.returncode})'
                    break
                time.sleep(.5)
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=20)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGTERM)
                    try:
                        process.wait(timeout=8)
                    except subprocess.TimeoutExpired:
                        os.killpg(process.pid, signal.SIGKILL)
                        process.wait()
    run = next(folder.glob('run_*'), None)
    result = dict(passed=False, reason=reason, verified=[], starts_match=False,
                  overlap_pairs=[], yielded=[], sim_seconds=0)
    if run and (run/'mission_config.yaml').is_file():
        try:
            result = assess(run, footprint, reason)
        except (OSError, KeyError, ValueError, yaml.YAMLError) as error:
            result['reason'] = f'{reason} / could not verify trial evidence: {error}'
    return dict(seed=seed, directory=folder.name, wall_seconds=round(time.monotonic()-started, 1), **result)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seeds', type=int, nargs='+', default=list(range(101, 109)))
    parser.add_argument('--repeats', type=int, default=2)
    parser.add_argument('--timeout', type=float, default=180., help='Wall seconds per mission')
    parser.add_argument('--domain', type=int, default=87, help='Local ROS domain reserved for this batch')
    parser.add_argument('--output', type=Path, default=WORKSPACE/'runs/part2_scenarios')
    args = parser.parse_args()
    if args.repeats < 1 or not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error('repeats and timeout must be positive')
    timestamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')
    batch = args.output.resolve()/f'{timestamp}_{uuid.uuid4().hex[:6]}'
    batch.mkdir(parents=True)
    print(batch, flush=True)
    urdf = WORKSPACE/'src/edgeai_robot_description/urdf/edgeai_robot_real.urdf.xacro'
    _, footprint = describe_robot(urdf, 'robot1')
    results = []
    for repeat in range(1, args.repeats+1):
        for seed in args.seeds:
            trial = batch/f'{len(results)+1:02d}_seed{seed}_r{repeat}'
            result = run_trial(trial, seed, args.timeout, args.domain, footprint)
            results.append(dict(repeat=repeat, **result))
            partial = batch/'results.tmp'
            partial.write_text(json.dumps(results, indent=2)+'\n')
            partial.replace(batch/'results.json')
            outcome = 'PASS' if result['passed'] else 'FAIL'
            print(f"{trial.name} {outcome} {result['sim_seconds']}s {result['reason']}", flush=True)
    return int(any(not row['passed'] for row in results))


def terminate(signum, frame):
    # Unwind run_trial's finally block even when a batch driver is terminated.
    raise SystemExit(128+signum)


if __name__ == '__main__':
    signal.signal(signal.SIGTERM, terminate)
    raise SystemExit(main())
