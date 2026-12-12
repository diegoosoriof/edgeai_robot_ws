"""Verify team telemetry admission over real local HTTP connections."""

from contextlib import closing
from http.client import HTTPConnection
import json
import time

import pytest

from edgeai_rescue.edge_wire import LEASE_SECONDS, MAX_FRAME, WIRE_VERSION
from edgeai_rescue.http_telemetry import STATE_PATH, TelemetryReceiver


@pytest.fixture
def receiver():
    with closing(TelemetryReceiver(('127.0.0.1', 0))) as receiver:
        receiver.register('robot2', 'map-a', 'session-a')
        yield receiver


def packet(**changes):
    return {'version': WIRE_VERSION, 'robot': 'robot2', 'map': 'map-a', 'session': 'session-a',
            'seq': 1, 'produced': time.monotonic(), 'state': {}, **changes}


def post(receiver, body, path=STATE_PATH):
    if isinstance(body, dict):
        body = json.dumps(body).encode()
    with closing(HTTPConnection(*receiver.address, timeout=1.)) as client:
        client.request('POST', path, body=body)
        reply = client.getresponse()
        return reply.status


@pytest.mark.parametrize('changes', [
    {'robot': 'robot3'}, {'map': 'other-map'}, {'session': 'previous'},
    {'seq': True}, {'produced': 0.}, {'produced': float('nan')},
])
def test_bad_identity_revision_session_or_age_never_enters_mailbox(receiver, changes):
    assert post(receiver, packet(**changes)) == 400
    assert receiver.drain('robot2') == []


def test_accepts_new_packets_and_rejects_replay_and_future_time(receiver):
    assert post(receiver, packet(seq=1)) == 204
    assert post(receiver, packet(seq=1)) == 400
    assert post(receiver, packet(seq=5, produced=time.monotonic() + 10.)) == 400
    assert post(receiver, packet(seq=5, produced=time.monotonic() - LEASE_SECONDS)) == 400
    assert post(receiver, packet(seq=5)) == 204
    assert [frame['seq'] for frame in receiver.drain('robot2')] == [1, 5]
    assert not receiver.drain('robot2')


def test_reconnection_discards_previous_packets_and_restarts_the_sequence(receiver):
    assert post(receiver, packet(seq=20)) == 204
    receiver.unregister('robot2')
    assert post(receiver, packet(seq=21)) == 400
    receiver.register('robot2', 'map-a', 'session-b')
    assert post(receiver, packet(seq=21)) == 400
    assert post(receiver, packet(session='session-b')) == 204
    assert [frame['seq'] for frame in receiver.drain('robot2')] == [1]


def test_rejects_wrong_path_duplicate_keys_and_large_body(receiver):
    assert post(receiver, packet(), '/odom') == 404
    assert post(receiver, b'{"seq":1,"seq":2}') == 400
    assert post(receiver, b'n' * (MAX_FRAME + 1)) == 413
    assert receiver.drain('robot2') == []
