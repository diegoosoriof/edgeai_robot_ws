"""Loopback HTTP and mock-adapter tests for the ROS-independent interpreter."""

from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import importlib.abc
import json
from pathlib import Path
import subprocess
import sys
import threading
import time

import numpy as np
import pytest

from edgeai_rescue.edge_coordinator import EdgeCoordinator
from edgeai_rescue.edge_client import main as edge_client_main
from edgeai_rescue.edge_demo import MockRobotAdapter, SIMULATION_FOOTPRINT, load_fixtures, run_instruction_demo
from edgeai_rescue.geometry import OccupancyGrid
from edgeai_rescue.instruction_interpreter import append_evidence, interpret_instruction
from edgeai_rescue.llm_client import LLMClient
from edgeai_rescue.mission_plan import extract_json, target_catalog


WORKSPACE = Path(__file__).resolve().parents[3]


class FakeResponse:
    def __init__(self, status=200, body=None, delay=0., headers=None):
        self.status, self.body, self.delay, self.headers = status, body, delay, headers or {}


def completion(content, model='fake-served-model'):
    return {'id': 'fake-response', 'model': model, 'choices': [
        {'message': {'role': 'assistant', 'content': content}}], 'usage': {'total_tokens': 7}}


def accepted(*tasks):
    return json.dumps({'status': 'accepted', 'tasks': list(tasks), 'reason': ''})


class FakeOpenAI:
    def __init__(self, models=None, responses=(), models_delay=0.):
        self.models = list(models or ['fake-model', 'second-model'])
        self.responses = deque(responses)
        self.models_delay = models_delay
        self.requests = []
        self.lock = threading.Lock()
        state = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *_):
                pass

            def _respond(self, status, body, headers=None):
                if isinstance(body, bytes):
                    data = body
                elif isinstance(body, str):
                    data = body.encode()
                else:
                    data = json.dumps(body).encode()
                self.send_response(status)
                self.send_header('Content-Type', 'application/json')
                self.send_header('Content-Length', str(len(data)))
                for name, value in (headers or {}).items():
                    self.send_header(name, value)
                self.end_headers()
                try:
                    self.wfile.write(data)
                except (BrokenPipeError, ConnectionResetError):
                    pass

            def do_GET(self):
                with state.lock:
                    state.requests.append({'method': 'GET', 'path': self.path})
                if state.models_delay:
                    time.sleep(state.models_delay)
                self._respond(200, {'data': [{'id': name} for name in state.models]})

            def do_POST(self):
                length = int(self.headers.get('Content-Length', '0'))
                payload = json.loads(self.rfile.read(length))
                with state.lock:
                    state.requests.append({'method': 'POST', 'path': self.path, 'payload': payload})
                    response = state.responses.popleft() if state.responses else FakeResponse(
                        500, {'error': 'no fake completion queued'})
                if response.delay:
                    time.sleep(response.delay)
                self._respond(response.status, response.body, response.headers)

        self.server = ThreadingHTTPServer(('127.0.0.1', 0), Handler)
        self.server.daemon_threads = True
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        self.api_base = f'http://127.0.0.1:{self.server.server_port}/v1'

    def close(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(timeout=2.)

    @property
    def posts(self):
        return [item for item in self.requests if item['method'] == 'POST']

    def queue_content(self, content, status=200, delay=0., headers=None):
        self.responses.append(FakeResponse(status, completion(content), delay, headers))


@pytest.fixture
def fake_server():
    server = FakeOpenAI()
    try:
        yield server
    finally:
        server.close()


def client_for(server, *, timeout=.5, max_response_bytes=1_000_000, api_key=''):
    return LLMClient(server.api_base, api_key, timeout, max_response_bytes)


def mission_catalog():
    config, _ = load_fixtures(WORKSPACE)
    return config, target_catalog(config)


def normal_task(target='S1', task_id='s1', depends_on=None):
    return {'id': task_id, 'target': target, 'type': 'normal',
            'depends_on': [] if depends_on is None else depends_on}


def cooperative_task(task_id='c1', depends_on=None):
    return {'id': task_id, 'target': 'C1', 'type': 'cooperative',
            'depends_on': [] if depends_on is None else depends_on}


def test_explicit_model_and_prompt_context_are_used_without_robot_or_geometry_output(fake_server):
    fake_server.queue_content(accepted(normal_task()))
    config, catalog = mission_catalog()
    result = interpret_instruction('Rescue S1.', catalog, ['robot1', 'robot2'],
                                   client_for(fake_server), model='explicit-model')
    assert result['outcome'] == 'accepted'
    assert not any(item['method'] == 'GET' for item in fake_server.requests)
    payload = fake_server.posts[0]['payload']
    assert payload['model'] == 'explicit-model'
    assert payload['temperature'] == 0. and payload['max_tokens'] == 1024 and payload['stream'] is False
    prompt = payload['messages'][1]['content']
    assert 'S1: type=normal, marker_id=1, target_id="S1", distinct_robots_required=1' in prompt
    assert 'C1: type=cooperative, marker_id=2, target_id="C1", distinct_robots_required=2' in prompt
    assert '["robot1", "robot2"]' in prompt and 'not confirmed live-available' in prompt
    assert '4.1' not in prompt and 'coordinates' in payload['messages'][0]['content']
    assert result['plan']['tasks'][0]['target'] == 'S1'


def test_model_discovery_selects_first_server_model(fake_server):
    fake_server.queue_content(accepted(normal_task()))
    _, catalog = mission_catalog()
    result = interpret_instruction('Rescue S1.', catalog, ['robot2'], client_for(fake_server))
    assert result['outcome'] == 'accepted'
    assert fake_server.requests[0] == {'method': 'GET', 'path': '/v1/models'}
    assert fake_server.posts[0]['payload']['model'] == 'fake-model'
    assert result['model'] == 'fake-model'


def test_json_mode_fallback_is_bounded_and_recorded(fake_server):
    fake_server.responses.extend([
        FakeResponse(422, {'error': 'response_format unsupported'}),
        FakeResponse(200, completion(accepted(normal_task()))),
    ])
    _, catalog = mission_catalog()
    result = interpret_instruction('Rescue S1.', catalog, ['robot2'], client_for(fake_server),
                                   model='explicit-model')
    assert result['outcome'] == 'accepted'
    assert len(fake_server.posts) == 2
    assert 'response_format' in fake_server.posts[0]['payload']
    assert 'response_format' not in fake_server.posts[1]['payload']
    assert result['evidence']['json_mode_fallbacks'] == 1
    assert result['retry_count'] == 1


def test_http_retry_count_is_bounded(fake_server):
    fake_server.responses.extend([
        FakeResponse(503, {'error': 'temporarily unavailable'}),
        FakeResponse(503, {'error': 'temporarily unavailable'}),
        FakeResponse(200, completion(accepted(normal_task()))),
    ])
    _, catalog = mission_catalog()
    result = interpret_instruction('Rescue S1.', catalog, ['robot2'], client_for(fake_server),
                                   model='explicit-model', max_attempts=2)
    assert result['outcome'] == 'rejected' and result['category'] == 'http_failure'
    assert result['retry_count'] == 1 and result['evidence']['completion_attempts'] == 2
    assert len(fake_server.posts) == 2


def test_non_retryable_http_error_is_not_retried(fake_server):
    fake_server.responses.append(FakeResponse(401, {'error': 'unauthorized'}))
    _, catalog = mission_catalog()
    result = interpret_instruction('Rescue S1.', catalog, ['robot2'], client_for(fake_server),
                                   model='explicit-model', max_attempts=4)
    assert result['outcome'] == 'rejected' and result['category'] == 'http_failure'
    assert result['evidence']['completion_attempts'] == 1
    assert len(fake_server.posts) == 1


def test_response_size_limit_rejects_oversized_completion(fake_server):
    fake_server.queue_content(accepted(normal_task())+' '*512)
    _, catalog = mission_catalog()
    result = interpret_instruction('Rescue S1.', catalog, ['robot2'],
                                   client_for(fake_server, max_response_bytes=256),
                                   model='explicit-model', max_attempts=1)
    assert result['outcome'] == 'rejected' and result['category'] == 'invalid_response'
    assert result['plan'] is None


def test_overall_deadline_stops_delayed_request_and_prevents_retries(fake_server):
    fake_server.queue_content(accepted(normal_task()), delay=.15)
    _, catalog = mission_catalog()
    result = interpret_instruction('Rescue S1.', catalog, ['robot2'], client_for(fake_server, timeout=.5),
                                   model='explicit-model', overall_timeout=.03, max_attempts=4)
    assert result['outcome'] == 'rejected' and result['category'] == 'timeout'
    assert result['evidence']['completion_attempts'] == 1
    assert len(fake_server.posts) == 1


def test_overall_deadline_includes_model_discovery_and_prevents_completion_request():
    server = FakeOpenAI(models_delay=.15)
    try:
        _, catalog = mission_catalog()
        result = interpret_instruction('Rescue S1.', catalog, ['robot2'], client_for(server, timeout=.5),
                                       overall_timeout=.03, max_attempts=3)
        assert result['outcome'] == 'rejected' and result['category'] == 'timeout'
        assert server.requests == [{'method': 'GET', 'path': '/v1/models'}]
    finally:
        server.close()


def test_overall_deadline_includes_response_parsing_and_prevents_retries(fake_server, monkeypatch):
    fake_server.queue_content('malformed response')
    _, catalog = mission_catalog()

    def slow_extract(content):
        time.sleep(.05)
        return extract_json(content)

    monkeypatch.setattr('edgeai_rescue.instruction_interpreter.extract_json', slow_extract)
    result = interpret_instruction('Rescue S1.', catalog, ['robot2'], client_for(fake_server, timeout=.5),
                                   model='explicit-model', overall_timeout=.02, max_attempts=3)
    assert result['outcome'] == 'rejected' and result['category'] == 'timeout'
    assert result['evidence']['completion_attempts'] == 1
    assert len(fake_server.posts) == 1


def test_json_mode_fallback_is_not_started_after_deadline(fake_server):
    fake_server.responses.append(FakeResponse(422, {'error': 'unsupported format'}, delay=.12))
    _, catalog = mission_catalog()
    result = interpret_instruction('Rescue S1.', catalog, ['robot2'], client_for(fake_server, timeout=.5),
                                   model='explicit-model', overall_timeout=.03, max_attempts=2)
    assert result['outcome'] == 'rejected' and result['category'] == 'timeout'
    assert result['evidence']['json_mode_fallbacks'] == 0
    assert len(fake_server.posts) == 1


def test_per_request_timeout_is_reported_and_mock_dispatches_nothing(fake_server):
    fake_server.queue_content(accepted(normal_task()), delay=.12)
    result = run_instruction_demo(WORKSPACE, 'Rescue S1.', client_for(fake_server, timeout=.02),
                                  model='explicit-model', overall_timeout=.5, max_attempts=1)
    assert result['interpretation']['category'] == 'timeout'
    assert result['mission'] is None and result['dispatches'] == []


def test_external_endpoints_and_redirects_are_rejected(fake_server):
    with pytest.raises(ValueError, match='External inference endpoints'):
        LLMClient('https://api.example.com/v1')
    fake_server.responses.append(FakeResponse(
        302, {'error': 'redirect'}, headers={'Location': 'http://127.0.0.1:9/external'}))
    _, catalog = mission_catalog()
    result = interpret_instruction('Rescue S1.', catalog, ['robot2'], client_for(fake_server),
                                   model='explicit-model', max_attempts=1)
    assert result['category'] == 'http_failure'
    assert len(fake_server.posts) == 1


@pytest.mark.parametrize('content', [
    json.dumps({'status': 'accepted', 'tasks': [normal_task('unknown')], 'reason': ''}),
    accepted(normal_task(), normal_task('unknown', 'bad')),
    json.dumps({'status': 'accepted', 'tasks': [cooperative_task()], 'reason': ''}).replace(
        '"type": "cooperative"', '"type": "normal"'),
    accepted(normal_task(), normal_task(task_id='duplicate')),
    accepted(normal_task('S1', 'a', ['b']), cooperative_task('b', ['a'])),
    accepted(normal_task('S1', 'a', ['missing'])),
    json.dumps({'status': 'accepted', 'tasks': [{**normal_task(), 'robots': ['robot1']}], 'reason': ''}),
    json.dumps({'status': 'accepted', 'tasks': [{**normal_task(), 'coordinates': [1, 2]}], 'reason': ''}),
    json.dumps({'status': 'accepted', 'tasks': [normal_task()], 'reason': '', 'robot': 'robot1'}),
    json.dumps({'status': 'accepted', 'tasks': [], 'reason': ''}),
])
def test_partially_invalid_or_unsupported_plans_never_dispatch(fake_server, content):
    fake_server.queue_content(content)
    result = run_instruction_demo(WORKSPACE, 'Rescue S1.', client_for(fake_server),
                                  model='explicit-model', max_attempts=1)
    assert result['interpretation']['outcome'] == 'rejected'
    assert result['interpretation']['category'] == 'invalid_plan'
    assert result['mission'] is None and result['dispatches'] == []


def test_malformed_responses_retry_only_to_the_configured_limit_and_never_dispatch(fake_server):
    fake_server.responses.extend([
        FakeResponse(200, completion('not JSON')),
        FakeResponse(200, completion('still not JSON')),
    ])
    result = run_instruction_demo(WORKSPACE, 'Rescue S1.', client_for(fake_server),
                                  model='explicit-model', max_attempts=2)
    assert result['interpretation']['outcome'] == 'rejected'
    assert result['interpretation']['category'] == 'invalid_response'
    assert result['interpretation']['retry_count'] == 1
    assert len(result['interpretation']['evidence']['rejected_attempts']) == 2
    assert result['interpretation']['evidence']['validation_errors']
    assert result['mission'] is None and result['dispatches'] == []
    assert len(fake_server.posts) == 2


def test_terminal_instruction_cli_rejects_before_connecting_to_robot_bridges(fake_server, tmp_path):
    fake_server.queue_content(accepted(normal_task('unknown')))
    rescue = WORKSPACE/'src/edgeai_rescue'
    args = [
        '--map-yaml', str(rescue/'maps/rescue_reference.yaml'),
        '--mission-config', str(rescue/'config/mission.yaml'),
        '--arena-share', str(WORKSPACE/'src/edgeai_robot_description'),
        '--footprint-file', str(rescue/'config/edge_footprint.yaml'),
        '--endpoint', 'robot2=127.0.0.1:39127',
        '--instruction', 'Rescue S1.',
        '--api-base', fake_server.api_base,
        '--model', 'explicit-model',
        '--evidence-dir', str(tmp_path),
    ]
    with pytest.raises(SystemExit) as error:
        edge_client_main(args)
    assert error.value.code == 2
    saved = json.loads((tmp_path/'instruction_interpretations.jsonl').read_text())
    assert saved['outcome'] == 'rejected' and saved['category'] == 'invalid_plan'


@pytest.mark.parametrize(('instruction', 'expected'), [
    ('Have robot1 rescue S1.', 'explicit robot selection'),
    ('Rescue S1 with robot2.', 'explicit robot selection'),
    ('Use robot99 to rescue S1.', 'explicit robot selection'),
    ('Create a virtual target at x=2, y=3.', 'virtual target creation'),
    ('Update the active mission while the robots are moving.', 'dynamic mission updates'),
    ('Add C1 to the current mission.', 'dynamic mission updates'),
    ('Navigate robot2 to coordinates x=1, y=2.', 'direct movement'),
])
def test_deferred_instructions_are_rejected_before_http_request(fake_server, instruction, expected):
    result = run_instruction_demo(WORKSPACE, instruction, client_for(fake_server), model='explicit-model')
    assert result['interpretation']['outcome'] == 'rejected'
    assert result['interpretation']['category'] == 'unsupported'
    assert expected in result['interpretation']['reason']
    assert result['mission'] is None and result['dispatches'] == []
    assert fake_server.requests == []


@pytest.mark.parametrize(('status', 'outcome', 'category'), [
    ('unsupported', 'rejected', 'unsupported'),
    ('clarification_required', 'clarification_required', 'clarification_required'),
])
def test_model_reported_unsupported_and_ambiguous_outcomes_dispatch_nothing(
        fake_server, status, outcome, category):
    fake_server.queue_content(json.dumps({'status': status, 'tasks': [], 'reason': 'Need more detail.'}))
    result = run_instruction_demo(WORKSPACE, 'Rescue the unclear target.', client_for(fake_server),
                                  model='explicit-model')
    assert result['interpretation']['outcome'] == outcome
    assert result['interpretation']['category'] == category
    assert result['mission'] is None and result['dispatches'] == []


def test_independent_tasks_remain_independent_in_accepted_plan(fake_server):
    fake_server.queue_content(accepted(normal_task(), cooperative_task()))
    _, catalog = mission_catalog()
    result = interpret_instruction('Rescue S1 and C1 in parallel.', catalog, ['robot1', 'robot2'],
                                   client_for(fake_server), model='explicit-model')
    assert result['outcome'] == 'accepted'
    assert {task['id']: task['depends_on'] for task in result['plan']['tasks']} == {'s1': [], 'c1': []}


def test_instruction_executes_normal_then_cooperative_rescue_with_mock_robots(fake_server):
    fake_server.queue_content(accepted(normal_task(), cooperative_task(depends_on=['s1'])))
    result = run_instruction_demo(WORKSPACE, 'Rescue S1 before C1.', client_for(fake_server),
                                  model='explicit-model')
    assert result['interpretation']['outcome'] == 'accepted'
    assert result['mission']['state'] == 'COMPLETED'
    tasks = result['mission']['tasks']
    assert tasks['s1']['state'] == tasks['c1']['state'] == 'COMPLETED'
    assert tasks['c1']['activated_at'] >= tasks['s1']['completed_at']
    assert tasks['c1']['completed_at'] > tasks['s1']['completed_at']
    assert len(result['dispatches']) >= 3


def test_structurally_valid_unreachable_task_does_not_block_independent_mock_rescue(fake_server):
    data = np.zeros((20, 20), dtype=np.int16)
    data[:, 10] = 100
    grid = OccupancyGrid(data, .05)
    config = {
        'map_frame': 'map',
        'robots': {'robot1': {'x': .25, 'y': .25, 'yaw': 0.},
                   'robot2': {'x': .25, 'y': .75, 'yaw': 0.}},
        'localization': {'max_tf_age': .5, 'max_pose_age': 2.5, 'max_scan_age': .5,
                         'max_xy_variance': .02, 'max_yaw_variance': .1,
                         'max_observation_gap': .5, 'ready_samples': 5},
        'executor': {'departure_distance': 0.},
        'targets': {
            'S1': {'id': 1, 'type': 'single_rescue', 'center': [.25, .25], 'radius': .12,
                   'hold_seconds': .2, 'slots': [[.25, .25, 0.]], 'staging': [[.25, .45, 0.]]},
            'isolated': {'id': 99, 'type': 'single_rescue', 'center': [.75, .25], 'radius': .12,
                         'hold_seconds': .2, 'slots': [[.75, .25, 0.]], 'staging': [[.75, .45, 0.]]},
        },
    }
    fake_server.queue_content(accepted(normal_task(), normal_task('isolated', 'isolated')))
    result = interpret_instruction('Rescue S1 and isolated.', target_catalog(config), list(config['robots']),
                                   client_for(fake_server), model='explicit-model')
    assert result['outcome'] == 'accepted'
    adapter = MockRobotAdapter(config['robots'], config['map_frame'])
    coordinator = EdgeCoordinator(config, grid, [(-.04, -.04), (.04, -.04), (.04, .04), (-.04, .04)], adapter)
    coordinator.submit_plan({'tasks': result['plan']['tasks']})
    for step in range(1, 101):
        coordinator.tick(step/10.)
        if coordinator.mission.terminal:
            break
    summary = coordinator.mission.summary()
    assert summary['tasks']['isolated']['state'] == 'INFEASIBLE'
    assert summary['tasks']['s1']['state'] == 'COMPLETED'
    assert summary['state'] == 'FAILED'
    assert [goal.label for goal in adapter.dispatched] == ['s1:slot0']


def test_evidence_contains_interpretation_but_never_api_credentials(fake_server, tmp_path):
    fake_server.queue_content(accepted(normal_task()))
    _, catalog = mission_catalog()
    result = interpret_instruction('Rescue S1.', catalog, ['robot2'],
                                   client_for(fake_server, api_key='local-secret'),
                                   model='explicit-model', request_id='request-123')
    path = tmp_path/'evidence.jsonl'
    append_evidence(path, result['evidence'])
    saved = json.loads(path.read_text())
    assert saved['request_id'] == 'request-123'
    assert saved['instruction'] == 'Rescue S1.'
    assert saved['prompt_messages'] and saved['raw_outputs']
    assert saved['accepted_normalized_plan'][0]['target'] == 'S1'
    assert saved['inference_duration'] >= 0. and saved['retry_count'] == 0
    assert saved['outcome'] == 'accepted'
    assert 'local-secret' not in path.read_text()
    assert 'Authorization' not in path.read_text()


def test_interpreter_and_standalone_modules_import_with_ros_blocked():
    source = """
import importlib.abc
from pathlib import Path
import sys

def forbidden(name):
    top = name.split('.')[0]
    return (top.startswith(('ament', 'rcl', 'ros', 'tf2', 'nav2', 'gazebo'))
            or top.endswith(('_msgs', '_srvs'))
            or top in {'launch', 'launch_ros', 'message_filters', 'xacro'})

attempts = []
class BlockRos(importlib.abc.MetaPathFinder):
    def find_spec(self, fullname, path=None, target=None):
        if forbidden(fullname):
            attempts.append(fullname)
            raise ImportError(f'ROS import attempted: {fullname}')

assert not any(map(forbidden, sys.modules))
sys.meta_path.insert(0, BlockRos())
sys.path.insert(0, str(Path(sys.argv[1])/'src/edgeai_rescue'))
import edgeai_rescue.llm_client
import edgeai_rescue.instruction_interpreter
import edgeai_rescue.mission_plan
import edgeai_rescue.edge_coordinator
import edgeai_rescue.edge_demo
import edgeai_rescue.edge_client
assert not attempts, attempts
assert not any(map(forbidden, sys.modules))
"""
    result = subprocess.run([sys.executable, '-I', '-B', '-c', source, str(WORKSPACE)],
                            capture_output=True, text=True, timeout=30)
    assert result.returncode == 0, result.stderr
