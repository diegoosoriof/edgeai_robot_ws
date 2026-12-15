"""Run the same folder and commands as a fresh Edge checkout."""

import json
import os
import subprocess
from pathlib import Path

import pytest


LAUNCHER = Path(__file__).resolve().parents[3] / 'edge_node/start.sh'


@pytest.fixture
def launch(tmp_path):
    """No build, ROS environment, live SSH command or existing run required."""
    env = dict(os.environ, HOME=str(tmp_path), EDGEAI_EDGE_ROOT=str(tmp_path / 'team'))
    env.pop('PYTHONPATH', None)
    ssh = tmp_path / 'ssh'
    ssh.write_text('#!/bin/sh\ntouch "$HOME/ssh-called"\nexit 1\n')
    ssh.chmod(0o700)
    env['PATH'] = str(tmp_path) + os.pathsep + env['PATH']

    def run(*args, check=True):
        return subprocess.run([str(LAUNCHER), *args], env=env, cwd=tmp_path, check=check,
                              text=True, capture_output=True, timeout=20)
    return run


def test_edge_can_be_checked_and_rehearsed_with_no_live_data(launch, tmp_path):
    """The self-test must never publish a synthetic map to the real inbox."""
    # Reproduce the Edge container where tar exists but nested paths fail.
    tar = tmp_path / 'tar'
    tar.write_text('#!/bin/sh\necho "tar: robot1/map.pgm: Cannot open: Function not implemented" >&2\nexit 2\n')
    tar.chmod(0o700)
    assert 'Edge ready' in launch('check').stdout
    assert json.loads(launch('status').stdout)['run_id'] is None
    result = launch('self-test').stdout
    assert 'PASS' in result and 'Part 2 download' in result
    assert json.loads(launch('status').stdout)['run_id'] is None
    assert not list((tmp_path / 'team').iterdir())
    assert not (tmp_path / 'ssh-called').exists()
    assert not (tmp_path / 'edgeai-stage1').exists()


def test_refuse_plan_without_a_real_run(launch, tmp_path):
    """An empty or invalid pointer must not cause a silent fallback to a demo."""
    assert launch('plan', check=False).returncode == 1
    assert launch('freeze', '--allow-incomplete', check=False).returncode == 1
    (tmp_path / 'team').mkdir(exist_ok=True)
    (tmp_path / 'team/current').write_text('../old')
    result = launch('watch', '--current', check=False)
    assert result.returncode == 1 and 'Invalid Part 1 run ID' in result.stderr
    assert not (tmp_path / 'team/runs').exists()
