import json
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import pytest

from edgeai_rescue.organizer_diagnostics import LocalOrganizerEmulator, request


def post_odometry(url, robot):
    body = json.dumps({'robot_id': robot, 'x': .1, 'y': .2, 'yaw': .3}).encode()
    return urlopen(Request(url, data=body, method='POST'), timeout=2.)


def test_synthetic_organizer_exchange_keeps_robot_state_separate():
    with LocalOrganizerEmulator(['atlas', 'rhea']) as emulator:
        assert request(emulator.endpoints['atlas'], 'atlas', 'PING')['message'] == 'PONG'
        with pytest.raises(ValueError, match='identity'):
            request(emulator.endpoints['rhea'], 'atlas', 'PING')
        with pytest.raises(ValueError, match='command'):
            request(emulator.endpoints['atlas'], 'atlas', 'GOAL')
        with post_odometry(emulator.odom_url, 'rhea') as reply:
            assert reply.status == 204
        with pytest.raises(HTTPError, match='400'):
            post_odometry(emulator.odom_url, 'unknown')
        request(emulator.endpoints['atlas'], 'atlas', 'STOP')
        assert emulator.snapshot() == {'received': {'atlas': 0, 'rhea': 1},
                                       'stop_twist': {'atlas': (0.,)*6, 'rhea': None}}


@pytest.mark.parametrize('address', ['127.0.0.1:8767', '127.0.0.1:8797', '192.0.2.1:18868'])
def test_diagnostics_refuse_organizer_and_nonlocal_endpoints(address):
    with pytest.raises(ValueError):
        request(address, 'atlas', 'PING')
