"""ROS-independent instruction interpretation and evidence recording."""

from datetime import datetime, timezone
import json
import math
from pathlib import Path
import re
import time
import uuid

from .llm_client import InferenceError, InferenceTimeoutError
from .mission_plan import build_messages, extract_json, repair_message, target_catalog, validate_instruction_response


MAX_INSTRUCTION_CHARS = 16_000
MAX_ATTEMPTS = 5
MAX_OVERALL_TIMEOUT = 600.


def _unsupported_requirement(instruction, robot_ids):
    text = instruction.lower()
    patterns = (
        (r'\b(?:create|invent|spawn|define)\b.{0,48}\b(?:virtual|new)?\s*(?:rescue\s+)?target\b',
         'virtual target creation is not supported'),
        (r'\b(?:update|modify|change|revise|amend|replace|remove|cancel)\b.{0,64}\b'
         r'(?:active\s+|current\s+)?(?:mission|plan|task)\b',
         'dynamic mission updates are not supported'),
        (r'\b(?:add|insert|remove|delete|replace)\b.{0,64}\b(?:to|from)\b.{0,32}\b'
         r'(?:existing|current|active)\b.{0,32}\b(?:mission|plan|task)\b',
         'dynamic mission updates are not supported'),
        (r'\b(?:while|during|as)\b.{0,64}\b(?:moving|executing|the mission)\b',
         'live mission updates are not supported'),
        (r'\b(?:move|drive|navigate|go)\s+(?:the\s+)?(?:robot|robots|unit|units)\b'
         r'|\bcoordinates?\b|\b(?:x|y)\s*[:=]\s*-?\d'
         r'|\b(?:move|drive|navigate|go)\b.{0,24}\b(?:to|at)\s+\(?[+-]?\d+(?:\.\d+)?\s*[, ]\s*[+-]?\d',
         'direct movement and coordinate requests are not supported'),
        (r'\b(?:assign|select|choose|pick|reserve)\b.{0,32}\b(?:robot|unit)\b',
         'explicit robot selection is not supported'),
        (r'\b(?:assign|select|choose|pick|reserve|send|use|have)\b.{0,32}\brobot[_ -]?[a-z0-9]+\b'
         r'|\brobot[_ -]?[a-z0-9]+\b.{0,32}\b(?:rescue|handle|approach|navigate|move)\b'
         r'|\b(?:with|using|by)\s+robot[_ -]?[a-z0-9]+\b',
         'explicit robot selection is not supported'),
    )
    for pattern, reason in patterns:
        if re.search(pattern, text):
            return reason
    for robot in robot_ids:
        name = re.escape(robot.lower())
        if re.search(r'\b(?:assign|select|choose|pick|reserve|send|use|have)\b.{0,32}\b' + name + r'\b'
                     r'|\b' + name + r'\b.{0,32}\b(?:rescue|handle|approach|navigate|move)\b'
                     r'|\b(?:with|using|by)\s+' + name + r'\b', text):
            return 'explicit robot selection is not supported'
    return None


def _validate_limits(overall_timeout, max_attempts, max_tokens, temperature):
    if (type(overall_timeout) not in (int, float) or not math.isfinite(overall_timeout)
            or not 0. < overall_timeout <= MAX_OVERALL_TIMEOUT):
        raise ValueError(f'overall_timeout must be finite and between 0 and {MAX_OVERALL_TIMEOUT} seconds')
    if type(max_attempts) is not int or not 1 <= max_attempts <= MAX_ATTEMPTS:
        raise ValueError(f'max_attempts must be between 1 and {MAX_ATTEMPTS}')
    if type(max_tokens) is not int or not 1 <= max_tokens <= 8192:
        raise ValueError('max_tokens must be between 1 and 8192')
    if (type(temperature) not in (int, float) or not math.isfinite(temperature)
            or not 0. <= temperature <= 2.):
        raise ValueError('temperature must be finite and between 0 and 2')


def _result(record, outcome, category, reason, plan=None, model=None, served_model=None, started=None):
    duration = max(0., time.monotonic()-(started if started is not None else time.monotonic()))
    record.update({
        'outcome': outcome,
        'category': category,
        'reason': reason,
        'selected_model': model,
        'served_model': served_model,
        'inference_duration': duration,
        'accepted_normalized_plan': plan['tasks'] if plan is not None else None,
    })
    return {'request_id': record['request_id'], 'outcome': outcome, 'category': category,
            'reason': reason, 'model': model, 'served_model': served_model,
            'plan': plan, 'inference_duration': duration, 'retry_count': record['retry_count'],
            'evidence': record}


def interpret_instruction(instruction, catalog, robot_ids, client, *, model='', overall_timeout=180.,
                          max_attempts=3, max_tokens=1024, temperature=0., json_mode=True, context=None,
                          request_id=None):
    """Interpret one initial instruction; return an accepted plan or a no-plan outcome."""
    started = time.monotonic()
    request_id = request_id or uuid.uuid4().hex
    instruction = instruction.strip() if isinstance(instruction, str) else ''
    record = {
        'request_id': request_id,
        'wall_time': datetime.now(timezone.utc).isoformat(),
        'instruction': instruction,
        'api_base': client.api_base,
        'selected_model': model or None,
        'prompt_messages': [],
        'completion_attempts': 0,
        'retry_count': 0,
        'json_mode_fallbacks': 0,
        'raw_outputs': [],
        'validation_errors': [],
        'rejected_attempts': [],
    }
    try:
        _validate_limits(overall_timeout, max_attempts, max_tokens, temperature)
    except ValueError as error:
        record['validation_errors'].append(str(error))
        return _result(record, 'rejected', 'invalid_configuration', str(error), started=started)

    if not instruction:
        return _result(record, 'rejected', 'empty_instruction', 'Instruction is empty', started=started)
    if len(instruction) > MAX_INSTRUCTION_CHARS:
        reason = f'Instruction exceeds the {MAX_INSTRUCTION_CHARS}-character limit'
        record['validation_errors'].append(reason)
        return _result(record, 'rejected', 'invalid_instruction', reason, started=started)
    if not isinstance(robot_ids, (list, tuple)) or not robot_ids or any(
            not isinstance(name, str) or not name for name in robot_ids):
        reason = 'Selected fleet must contain configured robot identities'
        record['validation_errors'].append(reason)
        return _result(record, 'rejected', 'invalid_fleet', reason, started=started)

    messages = build_messages(instruction, catalog, len(robot_ids), context=context, robot_ids=robot_ids)
    record['prompt_messages'] = list(messages)
    record['conversation'] = list(messages)
    unsupported = _unsupported_requirement(instruction, robot_ids)
    if unsupported:
        return _result(record, 'rejected', 'unsupported', unsupported, started=started)

    deadline = started+overall_timeout
    selected_model = model or None
    served_model = None
    if not selected_model:
        try:
            if time.monotonic() >= deadline:
                raise InferenceTimeoutError('Overall inference deadline expired before model discovery')
            models = client.models(deadline=deadline)
            if not models:
                reason = 'Inference server returned no models'
                record['validation_errors'].append(reason)
                return _result(record, 'rejected', 'invalid_response', reason, started=started)
            selected_model = models[0]
            record['selected_model'] = selected_model
        except InferenceError as error:
            record['rejected_attempts'].append({'phase': 'model_discovery', 'category': error.category,
                                                'error': str(error)})
            return _result(record, 'rejected', error.category, str(error), started=started)

    completion_attempts = 0
    last_error = None
    for attempt in range(1, max_attempts+1):
        if time.monotonic() >= deadline:
            last_error = InferenceTimeoutError('Overall inference deadline expired')
            break
        completion_attempts += 1
        record['completion_attempts'] = completion_attempts
        if completion_attempts > 1:
            record['retry_count'] += 1
        try:
            content, body, fallback_used = client.chat(
                selected_model, messages, temperature=temperature, max_tokens=max_tokens,
                json_mode=json_mode, deadline=deadline)
            if fallback_used:
                record['json_mode_fallbacks'] += 1
                record['retry_count'] += 1
            served_model = body.get('model')
            record['raw_outputs'].append({
                'attempt': completion_attempts,
                'content': content,
                'response_model': served_model,
                'system_fingerprint': body.get('system_fingerprint'),
                'usage': body.get('usage'),
                'json_mode_fallback': fallback_used,
            })
        except InferenceError as error:
            last_error = error
            record['rejected_attempts'].append({'attempt': completion_attempts, 'category': error.category,
                                                'error': str(error)})
            if not error.retryable or attempt == max_attempts or time.monotonic() >= deadline:
                break
            continue

        try:
            raw = extract_json(content)
        except ValueError as error:
            last_error = error
            record['validation_errors'].append(str(error))
            record['rejected_attempts'].append({'attempt': completion_attempts,
                                                'category': 'invalid_response', 'error': str(error)})
            if time.monotonic() >= deadline:
                last_error = InferenceTimeoutError('Overall inference deadline expired during response parsing')
                record['validation_errors'].append(str(last_error))
                break
            if attempt == max_attempts:
                break
            messages = messages+[{'role': 'assistant', 'content': content}, repair_message([str(error)])]
            record['conversation'] = list(messages)
            continue

        if time.monotonic() >= deadline:
            timeout_error = InferenceTimeoutError('Overall inference deadline expired during response parsing')
            record['validation_errors'].append(str(timeout_error))
            return _result(record, 'rejected', timeout_error.category, str(timeout_error),
                           model=selected_model, served_model=served_model, started=started)
        try:
            result = validate_instruction_response(raw, catalog, robot_ids)
        except ValueError as error:
            if time.monotonic() >= deadline:
                timeout_error = InferenceTimeoutError('Overall inference deadline expired during plan validation')
                record['validation_errors'].append(str(timeout_error))
                return _result(record, 'rejected', timeout_error.category, str(timeout_error),
                               model=selected_model, served_model=served_model, started=started)
            record['validation_errors'].append(str(error))
            record['rejected_attempts'].append({'attempt': completion_attempts,
                                                'category': 'invalid_plan', 'error': str(error)})
            return _result(record, 'rejected', 'invalid_plan', str(error), model=selected_model,
                           served_model=served_model, started=started)
        if time.monotonic() >= deadline:
            timeout_error = InferenceTimeoutError('Overall inference deadline expired during plan validation')
            record['validation_errors'].append(str(timeout_error))
            return _result(record, 'rejected', timeout_error.category, str(timeout_error),
                           model=selected_model, served_model=served_model, started=started)
        if result['outcome'] != 'accepted':
            return _result(record, result['outcome'], result['category'], result['reason'],
                           model=selected_model, served_model=served_model, started=started)
        return _result(record, 'accepted', 'accepted', '', result['plan'], selected_model,
                       served_model, started)

    if last_error is None:
        last_error = InferenceTimeoutError('Overall inference deadline expired')
    record['validation_errors'].append(str(last_error))
    category = last_error.category if isinstance(last_error, InferenceError) else 'invalid_response'
    return _result(record, 'rejected', category, str(last_error), model=selected_model,
                   served_model=served_model, started=started)


def append_evidence(path, evidence):
    """Append one local JSONL record without credentials or transport headers."""
    destination = Path(path)
    destination.parent.mkdir(parents=True, exist_ok=True)
    with destination.open('a', encoding='utf-8') as stream:
        stream.write(json.dumps(evidence, allow_nan=False, separators=(',', ':'))+'\n')
