"""Bridge between the operator's natural-language instruction and the task executor.

Rulebook 6.6-6.9: the instruction (``/rescue/instruction``, std_msgs/String) is
sent to the LLM served on the GPU edge node through an OpenAI-compatible chat
API (vLLM, Ollama, llama.cpp server, TGI, LM Studio). The reply is parsed and
validated into a structured task graph, which is published on
``/rescue/mission_plan`` for the executor. The LLM only decides what must be
done and in which order; robot allocation stays in the executor. Every request
is recorded: instruction, prompt, raw replies, plan, model and latency.
"""

import json
import os
import threading
import uuid

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from .instruction_interpreter import interpret_instruction
from .llm_client import LLMClient
from .mission_plan import target_catalog
from .ros_support import JsonEvidence, LATCHED, load_config


PLAN_QOS = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)


class LLMPlannerNode(Node):
    def __init__(self):
        super().__init__('rescue_llm_planner')
        self.config = load_config(self)
        self.catalog = target_catalog(self.config)
        self.num_robots = len(self.config['robots'])
        self.declare_parameter('api_base', 'http://127.0.0.1:8000/v1')
        self.declare_parameter('model', '')  # Empty: first model listed by the server.
        self.declare_parameter('api_key', '')  # Falls back to the LLM_API_KEY environment variable.
        self.declare_parameter('temperature', 0.)
        self.declare_parameter('max_tokens', 1024)
        self.declare_parameter('timeout', 120.)
        self.declare_parameter('overall_timeout', 180.)
        self.declare_parameter('max_response_bytes', 1000000)
        self.declare_parameter('json_mode', True)
        self.declare_parameter('max_attempts', 3)
        self.declare_parameter('evidence_dir', 'rescue_evidence')
        value = self.get_parameter
        self.client = LLMClient(value('api_base').value, value('api_key').value or os.environ.get('LLM_API_KEY', ''),
                                value('timeout').value, value('max_response_bytes').value)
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
        request_id = uuid.uuid4().hex
        try:
            self.publish_status('interpreting', request_id=request_id, instruction=instruction)
            result = interpret_instruction(
                instruction, self.catalog, list(self.config['robots']), self.client, model=self.model,
                overall_timeout=self.get_parameter('overall_timeout').value,
                max_attempts=self.get_parameter('max_attempts').value,
                max_tokens=self.get_parameter('max_tokens').value,
                temperature=self.get_parameter('temperature').value,
                json_mode=self.get_parameter('json_mode').value, request_id=request_id)
            if result['model']:
                self.model = result['model']
            accepted = result['outcome'] == 'accepted'
            plan = result['plan'] if accepted else {
                'valid': False, 'reason': result['reason'], 'tasks': [], 'rejected': [],
                'warnings': [], 'notes': '',
            }
            plan.update({'plan_id': request_id, 'instruction': instruction, 'model': self.model,
                         'served_model': result['served_model']})
            record = result['evidence']
            record.update({'plan_id': request_id, 'ros_time': self.get_clock().now().nanoseconds*1e-9,
                           'plan': plan, 'latency': result['inference_duration'],
                           'replies': record['raw_outputs'], 'errors': record['validation_errors']})
            self.evidence.write(record)
            self.plan_pub.publish(String(data=json.dumps(plan)))
            self.log_plan(plan, record['latency'])
            state = 'done' if accepted else (
                'clarification_required' if result['outcome'] == 'clarification_required' else 'invalid')
            self.publish_status(state, plan_id=request_id, outcome=result['outcome'],
                                category=result['category'], reason=result['reason'],
                                tasks=len(plan['tasks']), rejected=plan['rejected'])
        except OSError as error:
            self.get_logger().error(f'Could not persist LLM evidence: {error}; no plan was published')
            self.publish_status('error', request_id=request_id, reason=str(error))
        finally:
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
