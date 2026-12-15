"""Receive one Part 1 run, freeze the four measured poses and prepare Part 2 on Edge."""

import argparse
import json
import os
import shutil
import sys
import time
from hashlib import sha256
from pathlib import Path
from tempfile import TemporaryDirectory

from edgeai_aruco.stage1_upload import edge_root

from edgeai_rescue.edge_snapshot import WaitingForLocalization, freeze, status
from edgeai_rescue.stage2_plan import plan_submission

import numpy as np

import yaml


def check(root):
    """Check local prerequisites without touching any incoming or frozen data."""
    missing = [name for name in ('tar', 'sha256sum', 'cmp', 'mktemp', 'mv', 'flock', 'python3')
               if not shutil.which(name)]
    if missing:
        raise ValueError(f'Missing transfer tools: {", ".join(missing)}')
    root.mkdir(exist_ok=True, parents=True)
    with TemporaryDirectory(dir=root):
        pass
    print(f'Edge ready at {root} with Python {sys.version.split()[0]}, '
          f'NumPy {np.__version__}, PyYAML {yaml.__version__}')


def prepare(root, run_id):
    """Publish a complete proposal once and bind it to the exact frozen submission."""
    bundle = freeze(root, run_id)
    path = bundle.parent / 'plan.json'
    binding = {'run_id': bundle.parent.name,
               'submission_sha256': sha256((bundle.parent / 'frozen.sha256').read_bytes()).hexdigest()}
    if not path.exists():
        proposal = dict(plan_submission(bundle), **binding)
        with TemporaryDirectory(dir=bundle.parent, prefix='.plan-') as tmp:
            candidate = Path(tmp) / path.name
            candidate.write_text(json.dumps(proposal, indent=2, allow_nan=False) + '\n')
            try:
                os.link(candidate, path)
            except FileExistsError:
                pass  # A second watcher finished first.
    if path.is_symlink() or not path.is_file():
        raise ValueError(f'Invalid plan path {path}')
    plan = json.loads(path.read_bytes())
    if not isinstance(plan, dict) or any(plan.get(k) != v for k, v in binding.items()):
        raise ValueError('Existing plan references a different Stage 1 submission')
    print(f'Frozen submission at {bundle}')
    print(f'Part 2 proposal at {path}')
    for task in plan['tasks']:
        print(f"  {task['target_id']} → {', '.join(task['goals'])}")
    if not plan['tasks']:
        print('No tasks could be assigned.')
    for key in ('skipped', 'excluded_robots', 'start_checks'):
        if plan[key]:
            print(f'  {key} = {plan[key]}')
    print('No motion commands sent. Wait for the official Part 2 start.')
    return path


def _describe(state):
    rows = []
    for name, row in state['robots'].items():
        detail = f" ({row['reason']})" if row.get('reason') else ''
        rows.append(f"{name} {row['status']}{detail}")
    return ' | '.join(rows)


def watch(root, run_id=None, *, current=False):
    """Ignore old pointers on startup. Once selected, never switch to a different run."""
    pointer = root / 'current'
    if run_id is None:
        previous = pointer.read_text().strip() if not current and pointer.exists() else None
        if previous:
            print(f'Waiting for a new upload after {previous}. Use watch --current to resume that run.', flush=True)
        elif not pointer.exists():
            print('Waiting for Dopey to upload a map.', flush=True)
        while True:
            if pointer.exists():
                run_id = pointer.read_text().strip()
                if run_id != previous:
                    break
            time.sleep(.5)
    previous = None
    while True:
        state = status(root, run_id)
        line = _describe(state)
        if previous is None:
            print(f"Dopey run {run_id} has {len(state['targets'])} target(s) on map {state['map_revision']}")
            if state['organizer_transform'] is None:
                print('Warning: map has no organizer transform.')
        if line != previous:
            print(line, flush=True)
            previous = line
        if state['ready']:
            try:
                return prepare(root, run_id)
            except WaitingForLocalization:
                # A live pose can expire or be withdrawn between the preview and publication.
                pass
        elif state['frozen']:
            raise ValueError('Part 1 was frozen incomplete. Automatic planning is withheld.')
        time.sleep(.5)


def main(argv=None):
    """Run a single Edge command with private permissions for new data."""
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    commands.add_parser('check', help='Verify Edge runtime and writable directory')
    commands.add_parser('self-test', help='Rehearse the full handoff in a temporary directory, without SSH or ROS')
    part2 = commands.add_parser('part2', help='Connect the four hardware agents and wait for the official start')
    part2.add_argument('--run-id', required=True, help='Exact frozen Dopey run ID')
    part2.add_argument('--duration', type=int, default=480, help='Official time limit in seconds (draft default 480)')
    for command, help_text in (
            ('watch', 'Wait for the next upload, then freeze and prepare assignments automatically'),
            ('status', 'Print current reports or the frozen submission as JSON'),
            ('freeze', 'Save the current four rows once, without starting Part 2'),
            ('plan', 'Freeze if ready and prepare Part 2 assignments')):
        sub = commands.add_parser(command, help=help_text)
        selection = sub.add_mutually_exclusive_group()
        selection.add_argument('--run-id', help='Select a specific uploaded run')
        if command == 'watch':
            selection.add_argument('--current', action='store_true', help='Include an already uploaded run')
        if command == 'freeze':
            sub.add_argument('--allow-incomplete', action='store_true',
                             help='At the deadline only, preserve missing observations as blank poses')
    args = parser.parse_args(argv)
    os.umask(0o077)
    try:
        if args.command == 'self-test':
            from self_test import rehearse
            rehearse(watch)
            return
        root = Path(edge_root() or Path.home() / 'edgeai-stage1')
        if args.command == 'check':
            check(root)
        elif args.command == 'status':
            print(json.dumps(status(root, args.run_id), indent=2, allow_nan=False))
        elif args.command == 'freeze':
            print(freeze(root, args.run_id, allow_incomplete=args.allow_incomplete))
        elif args.command == 'plan':
            prepare(root, args.run_id)
        elif args.command == 'part2':
            from part2 import serve
            serve(root, args.run_id, args.duration)
        else:
            check(root)
            watch(root, args.run_id, current=args.current)
    except KeyboardInterrupt:
        parser.exit(130, 'Edge watcher stopped. Existing submissions are unchanged.\n')
    except (OSError, KeyError, TypeError, ValueError, RuntimeError, yaml.YAMLError) as exc:
        parser.exit(1, f'Edge could not complete {args.command}: {exc}\n')


if __name__ == '__main__':
    main()
