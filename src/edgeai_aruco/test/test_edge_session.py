"""Rehearse one interactive Edge connection using only local command stubs."""

import json
import os
import shutil
import subprocess
import sys
from pathlib import Path

from edgeai_aruco.stage1_upload import run_ssh

import pytest


ROOT = Path(__file__).resolve().parents[3]
WRAPPER = str(ROOT / 'edge_session.sh')
TARGET = 'team@team-edge'


@pytest.fixture
def session(tmp_path, monkeypatch):
    """Record each SSH invocation and emulate the control path without sockets."""
    for key in ('EDGEAI_SSH_TARGET', 'EDGEAI_SSH_CONTROL', 'EDGE_SSH'):
        monkeypatch.delenv(key, raising=False)
    monkeypatch.setenv('HOME', str(tmp_path))
    monkeypatch.setenv('PATH', str(tmp_path), prepend=os.pathsep)
    monkeypatch.setenv('PYTHONPATH', str(ROOT / 'src/edgeai_aruco'), prepend=os.pathsep)
    ssh = tmp_path / 'ssh'
    ssh.write_text("""#!/usr/bin/env python3
import json, os, subprocess, sys
from pathlib import Path
args = sys.argv[1:]
with (Path.home() / 'ssh.jsonl').open('a') as log:
    print(json.dumps(args), file=log)
if 'ControlMaster=yes' in args:
    control = Path(args[args.index('-S') + 1])
    assert control.parent.stat().st_mode & 0o777 == 0o700
    if os.getenv('FAIL') == 'login':
        sys.exit(255)
    control.touch()
elif '-O' in args:
    assert args[-2] == 'exit'
elif 'test -w "$HOME"' in args[-1]:
    if os.getenv('FAIL') == 'preflight':
        sys.exit(1)
    subprocess.run(['sh', '-c', args[-1]], check=True)
else:
    print('ok')
""")
    ssh.chmod(0o700)

    def calls():
        return [json.loads(line) for line in (tmp_path / 'ssh.jsonl').read_text().splitlines()]

    return calls


def test_wrapper_reuses_private_session_for_upload_and_worker(session):
    """The parked connection argument cannot supersede the verified login."""
    subprocess.run([WRAPPER, TARGET, sys.executable, '-c', """
import os
from edgeai_aruco.stage1_upload import run_ssh
target = os.environ['EDGE_SSH']
assert run_ssh(target, 'upload') == b'ok\\n'
assert run_ssh(target, 'parked', control_path='/unused') == b'ok\\n'
"""], check=True)
    login, preflight, upload, parked, close = session()
    control = Path(login[login.index('-S') + 1])
    for args in (login, preflight, upload, parked, close):
        assert TARGET in args
        assert args[args.index('-S') + 1] == str(control)
        assert {'StrictHostKeyChecking=yes', 'ClearAllForwardings=yes', 'ForwardAgent=no', 'ForwardX11=no'} <= set(args)
    assert {'ControlMaster=yes', 'ControlPersist=no', 'BatchMode=no', '-fN'} <= set(login)
    for args in (preflight, upload, parked):
        assert {'ControlMaster=no', 'BatchMode=yes', 'ProxyCommand=false'} <= set(args)
    assert close[-3:] == ['-O', 'exit', TARGET]
    assert not control.parent.exists()


def test_session_rejects_mismatched_target_even_if_edge_ssh_changes(session, monkeypatch):
    """A control socket can never silently reroute a different requested login."""
    monkeypatch.setenv('EDGEAI_SSH_TARGET', TARGET)
    monkeypatch.setenv('EDGEAI_SSH_CONTROL', '/unused')
    monkeypatch.setenv('EDGE_SSH', 'other@team-edge')
    with pytest.raises(ValueError, match='exact'):
        run_ssh('other@team-edge', 'upload')
    assert not (Path.home() / 'ssh.jsonl').exists()


@pytest.mark.parametrize('failure,code', [('login', 255), ('preflight', 1), ('child', 42)])
def test_failed_session_cleans_up_and_preserves_exit_code(session, monkeypatch, failure, code):
    """Stop before launch if login or the dependency check fails."""
    monkeypatch.setenv('FAIL', failure)
    result = subprocess.run([WRAPPER, TARGET, 'sh', '-c', 'exit 42'])
    assert result.returncode == code
    calls = session()
    control = Path(calls[0][calls[0].index('-S') + 1])
    assert not control.parent.exists()
    if failure != 'login':
        assert calls[-1][-3:] == ['-O', 'exit', TARGET]


@pytest.mark.parametrize('target', ['-V', 'user@edge;echo bad', 'user@host:2222'])
def test_bad_target_rejected_before_login(session, target):
    """Use a verified SSH alias for custom ports and prohibit injected options."""
    assert subprocess.run([WRAPPER, target, 'true']).returncode == 2
    assert not (Path.home() / 'ssh.jsonl').exists()


@pytest.mark.parametrize('wrapped,args,expected', [
    (True, ['--hardware', 'robot_count:=1'], [f'edge_ssh:={TARGET}']),
    (True, ['--hardware'], [f'edge_ssh:={TARGET}']),
    (True, ['--hardware', 'edge_ssh:='], ['edge_ssh:=']),
    (True, ['--hardware', 'robot_count:=4'], []),
    (True, ['robot_count:=1'], []),
    (False, ['--hardware', 'robot_count:=1'], []),
])
def test_inject_login_only_for_wrapped_single_hardware_launch(session, tmp_path, monkeypatch, wrapped, args, expected):
    """Substitute only workspace setup and ros2, keeping the real argument parser."""
    monkeypatch.setenv('EDGE_SSH', 'standalone-alias')
    script = shutil.copy(ROOT / 'start_part1.sh', tmp_path)
    (tmp_path / 'setup_part1.bash').touch()
    ros = tmp_path / 'ros2'
    ros.write_text('#!/bin/sh\nprintf "%s\\n" "$@"\n')
    ros.chmod(0o700)
    prefix = [WRAPPER, TARGET] if wrapped else []
    output = subprocess.check_output([*prefix, script, *args], text=True)
    assert [a for a in output.splitlines() if a.startswith('edge_ssh:=')] == expected


def test_standalone_worker_keeps_its_own_noninteractive_connection(session):
    """Do not require the wrapper for key-based SSH."""
    run_ssh(TARGET, 'poll', control_path='/worker/socket')
    args, = session()
    assert args[args.index('-S') + 1] == '/worker/socket'
    assert {'BatchMode=yes', 'ControlMaster=auto', 'ControlPersist=10s'} <= set(args)
