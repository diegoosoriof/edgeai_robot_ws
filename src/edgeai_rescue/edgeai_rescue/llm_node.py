"""Bridge between the operator's natural-language instruction and the task executor.

Rulebook 6.6-6.9: the instruction (``/rescue/instruction``, std_msgs/String) is
sent to the LLM served on the GPU edge node through an OpenAI-compatible chat
API (vLLM, Ollama, llama.cpp server, TGI, LM Studio). The reply is parsed and
validated into a structured task graph, which is published on
``/rescue/mission_plan`` for the executor. The LLM only decides what must be
done and in which order; robot allocation stays in the executor. Every request
is recorded: instruction, prompt, raw replies, plan, model and latency.
"""

from datetime import datetime, timezone
import json
import os
import threading
import time
import urllib.error
import urllib.request
import uuid

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from .mission_plan import build_messages, extract_json, repair_message, target_catalog, validate_plan
from .ros_support import JsonEvidence, LATCHED, load_config


PLAN_QOS = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)


class LLMClient:
    """Minimal OpenAI-compatible chat client using only the standard library."""

    def __init__(self, api_base, api_key='', timeout=60.):
        self.api_base, self.api_key, self.timeout = api_base.rstrip('/'), api_key, timeout

    def request(self, path, payload=None):
        headers = {'Content-Type': 'application/json'}
        if self.api_key:
            headers['Authorization'] = f'Bearer {self.api_key}'
        data = json.dumps(payload).encode() if payload is not None else None
        request = urllib.request.Request(self.api_base+path, data=data, headers=headers,
                                         method='POST' if data is not None else 'GET')
        with urllib.request.urlopen(request, timeout=self.timeout) as response:
            return json.loads(response.read().decode())

    def models(self):
        return [item['id'] for item in self.request('/models').get('data', [])]

    def chat(self, model, messages, temperature=0., max_tokens=1024, json_mode=True):
        payload = {'model': model, 'messages': messages, 'temperature': temperature,
                   'max_tokens': max_tokens, 'stream': False}
        if json_mode:
            payload['response_format'] = {'type': 'json_object'}
        try:
            body = self.request('/chat/completions', payload)
        except urllib.error.HTTPError as error:
            if not json_mode or error.code not in (400, 422):
                raise
            # Some servers do not implement response_format; the prompt still asks for JSON.
            payload.pop('response_format')
            body = self.request('/chat/completions', payload)
        return body['choices'][0]['message'].get('content') or '', body


class LLMPlannerNode(Node):
    def __init__(self):
        super().__init__('rescue_llm_planner')
        self.config = load_config(self)
        self.catalog = target_catalog(self.config)
        self.num_robots = len(self.config['robots'])
        self.declare_parameter('api_base', 'http://localhost:8000/v1')
        self.declare_parameter('model', '')  # Empty: first model listed by the server.
        self.declare_parameter('api_key', '')  # Falls back to the LLM_API_KEY environment variable.
        self.declare_parameter('temperature', 0.)
        self.declare_parameter('max_tokens', 1024)
        self.declare_parameter('timeout', 120.)
        self.declare_parameter('json_mode', True)
        self.declare_parameter('max_attempts', 3)
        self.declare_parameter('evidence_dir', 'rescue_evidence')
        value = self.get_parameter
        self.client = LLMClient(value('api_base').value, value('api_key').value or os.environ.get('LLM_API_KEY', ''),
                                value('timeout').value)
        self.model = value('model').value
        self.evidence = JsonEvidence(value('evidence_dir').value, 'llm_records.jsonl')
        self.busy = threading.Lock()
        self.plan_pub = self.create_publisher(String, '/rescue/mission_plan', PLAN_QOS)
        self.status_pub = self.create_publisher(String, '/rescue/llm_status', LATCHED)
        self.instruction_sub = self.create_subscription(String, '/rescue/instruction', self.on_instruction, 10)
        self.publish_status('idle', reason=f'waiting for /rescue/instruction; targets {sorted(self.catalog)}, '
                                           f'{self.num_robots} robot(s)')
        self.get_logger().info(f'LLM planner using {value("api_base").value} '
                               f'(model: {self.model or "auto"}); send instructions on /rescue/instruction')

    def publish_status(self, state, **details):
        self.status_pub.publish(String(data=json.dumps({'state': state, 'model': self.model, **details})))

    def on_instruction(self, message):
        instruction = message.data.strip()
        if not instruction:
            return
        if not self.busy.acquire(blocking=False):
            self.get_logger().warning('An instruction is already being interpreted; ignoring the new one')
            self.publish_status('busy', reason='instruction ignored while another is processed',
                                instruction=instruction)
            return
        threading.Thread(target=self.interpret, args=(instruction,), daemon=True).start()

    def interpret(self, instruction):
        plan_id = datetime.now(timezone.utc).strftime('plan_%Y%m%dT%H%M%SZ_')+uuid.uuid4().hex[:4]
        record = {'plan_id': plan_id, 'wall_time': datetime.now(timezone.utc).isoformat(),
                  'ros_time': self.get_clock().now().nanoseconds*1e-9, 'instruction': instruction,
                  'api_base': self.client.api_base, 'replies': [], 'errors': []}
        try:
            self.publish_status('interpreting', plan_id=plan_id, instruction=instruction)
            if not self.model:
                models = self.client.models()
                if not models:
                    raise RuntimeError('LLM server lists no models; set the model parameter')
                self.model = models[0]
            record['model'] = self.model
            messages = build_messages(instruction, self.catalog, self.num_robots)
            record['messages'] = list(messages)
            plan, started = None, time.monotonic()
            for attempt in range(max(1, self.get_parameter('max_attempts').value)):
                content, body = self.client.chat(self.model, messages, self.get_parameter('temperature').value,
                                                 self.get_parameter('max_tokens').value,
                                                 self.get_parameter('json_mode').value)
                record['replies'].append({'content': content, 'model': body.get('model'),
                                          'system_fingerprint': body.get('system_fingerprint'),
                                          'usage': body.get('usage')})
                try:
                    plan = validate_plan(extract_json(content), self.catalog, self.num_robots)
                    if plan['valid'] or 'cycle' not in plan['reason']:
                        break
                    errors = [plan['reason']]
                except ValueError as error:
                    plan, errors = None, [str(error)]
                record['errors'].extend(errors)
                self.get_logger().warning(f'LLM reply {attempt+1} unusable: {errors[0]}')
                messages = messages+[{'role': 'assistant', 'content': content}, repair_message(errors)]
            record['latency'] = time.monotonic()-started
            if plan is None:
                plan = {'valid': False, 'reason': f'no parsable plan: {record["errors"][-1]}', 'tasks': [],
                        'rejected': [], 'warnings': [], 'notes': ''}
            plan.update({'plan_id': plan_id, 'instruction': instruction, 'model': self.model,
                         'served_model': record['replies'][-1]['model'] if record['replies'] else None})
            record['plan'] = plan
            self.plan_pub.publish(String(data=json.dumps(plan)))
            self.log_plan(plan, record['latency'])
            self.publish_status('done' if plan['valid'] else 'invalid', plan_id=plan_id, reason=plan['reason'],
                                tasks=len(plan['tasks']), rejected=plan['rejected'])
        except (OSError, RuntimeError, KeyError, ValueError, json.JSONDecodeError) as error:
            record['errors'].append(f'{type(error).__name__}: {error}')
            self.get_logger().error(f'LLM request failed: {error}; no plan published, robots stay safe')
            self.publish_status('error', plan_id=plan_id, reason=str(error))
        finally:
            self.evidence.write(record)
            self.busy.release()

    def log_plan(self, plan, latency):
        logger = self.get_logger()
        logger.info(f'Plan {plan["plan_id"]} from {self.model} in {latency:.1f}s, valid={plan["valid"]} '
                    f'{plan["reason"]}')
        for task in plan['tasks']:
            logger.info(f'  {task["id"]}: {task["type"]} {task["target"]} after {task["depends_on"] or "-"} '
                        f'priority {task["priority"]}')
        for item in plan['rejected']:
            logger.warning(f'  rejected {item["id"]} ({item["target"]}): {item["reason"]}')
        for warning in plan['warnings']:
            logger.warning(f'  {warning}')


def main(args=None):
    rclpy.init(args=args)
    node = LLMPlannerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.evidence.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
