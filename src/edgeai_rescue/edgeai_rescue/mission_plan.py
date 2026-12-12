"""Structured mission plans: LLM prompt, response parsing and validation.

A plan is a task graph. Each task rescues one known target and is either
``normal`` (one robot) or ``cooperative`` (two robots). ``depends_on`` lists task
ids that must be completed before the task may start. Tasks without a mutual
dependency may run in parallel. Robot selection is deliberately absent: the
executor allocates robots (Rulebook 6.7).
"""

import json
import re


TASK_TYPES = ('normal', 'cooperative')
CONFIG_TYPES = {'single_rescue': 'normal', 'normal': 'normal',
                'cooperative_rescue': 'cooperative', 'cooperative': 'cooperative'}


def target_catalog(config):
    """Targets known to the team system, keyed by target name."""
    return {name: {'name': name, 'target_id': name, 'marker_id': target.get('id'),
                   'type': CONFIG_TYPES.get(target.get('type'), 'normal'),
                   'robots_required': 2 if CONFIG_TYPES.get(target.get('type'), 'normal') == 'cooperative' else 1}
            for name, target in config['targets'].items()}


SYSTEM_PROMPT = """You interpret one initial natural-language rescue instruction.
Return exactly one JSON object with exactly these top-level fields:
{"status":"accepted|rejected|unsupported|clarification_required","tasks":[...],"reason":"..."}

For status "accepted", use a non-empty tasks list and an empty reason. Each task has exactly:
{"id":"unique short id","target":"configured target_id or marker_id","type":"normal|cooperative",
 "depends_on":["task ids that must be completed first"],"priority":0}
The priority field is optional and must be an integer. For all other statuses, tasks must be [] and
reason must explain the rejection, unsupported request, or clarification needed.

Use only target_id and marker_id values listed in the user message. The configured target catalog is
authoritative: "normal" requires one distinct robot and "cooperative" requires two. Do not change
the configured rescue type. Never output robot identities or assignments, coordinates, rescue
geometry, navigation goals, or movement commands. Robot allocation and all physical feasibility
checks belong to the deterministic coordinator.

This interface accepts only a single initial set of rescues for configured targets. Mark explicit
robot selection, creating virtual/new targets, changing an active mission, live task updates, direct
movement/coordinate requests, and other unsupported work as "unsupported". If the requested target,
order, or meaning is ambiguous, use "clarification_required"; do not guess.

Create one task per requested target. Use dependency edges only for explicit ordering such as
"before", "after", "once completed", or "then". Wording such as "and", "meanwhile", or "in parallel"
does not impose an edge. Do not invent ordering constraints. Never silently omit, merge, or repair a
requested task to make a plan executable."""


def build_messages(instruction, catalog, num_robots, context=None, robot_ids=None):
    """Chat messages (OpenAI format) for one instruction."""
    lines = [f'- {name}: type={item["type"]}, marker_id={json.dumps(item["marker_id"])}, '
             f'target_id={json.dumps(item.get("target_id", name))}, '
             f'distinct_robots_required={item.get("robots_required", 2 if item["type"] == "cooperative" else 1)}'
             for name, item in catalog.items()]
    names = list(robot_ids or [])
    fleet = (f'Selected/configured robot identities: {json.dumps(names)}; '
             f'count={num_robots}. These identities are not confirmed live-available; '
             'the coordinator checks readiness and availability before dispatch.')
    if not names:
        fleet = (f'Configured robot count: {num_robots}; identities were not supplied. '
                 'Live availability is not known to the interpreter.')
    user = ('Known configured targets:\n' + '\n'.join(lines) +
            f'\n\n{fleet}' +
            (f'\n\nAdditional mission context: {json.dumps(context, sort_keys=True)}' if context else '') +
            f'\n\nInstruction as a JSON string: {json.dumps(instruction.strip(), ensure_ascii=True)}'
            '\n\nReturn only the required JSON object.')
    return [{'role': 'system', 'content': SYSTEM_PROMPT}, {'role': 'user', 'content': user}]


def repair_message(errors):
    return {'role': 'user', 'content': 'Your previous reply was malformed or incomplete: ' +
            '; '.join(errors) + '. Return only the required JSON object, preserving the instruction.'}


class StrictPlanError(ValueError):
    """An instruction response cannot be accepted as a complete executable plan."""


def validate_instruction_response(raw, catalog, robot_ids):
    """All-or-nothing validation for new instruction-derived plans.

    The legacy ``validate_plan`` remains permissive for existing structured-plan consumers.
    """
    if not isinstance(raw, dict):
        raise StrictPlanError('expected a JSON object')
    if set(raw) != {'status', 'tasks', 'reason'}:
        raise StrictPlanError('response must contain exactly status, tasks, and reason')
    status, tasks, reason = raw['status'], raw['tasks'], raw['reason']
    if status not in ('accepted', 'rejected', 'unsupported', 'clarification_required'):
        raise StrictPlanError('status must be accepted, rejected, unsupported, or clarification_required')
    if not isinstance(reason, str):
        raise StrictPlanError('reason must be a string')
    if not isinstance(tasks, list):
        raise StrictPlanError('tasks must be a list')
    if status != 'accepted':
        if tasks or not reason.strip():
            raise StrictPlanError('non-accepted outcomes require no tasks and a non-empty reason')
        outcome = 'clarification_required' if status == 'clarification_required' else 'rejected'
        category = 'unsupported' if status == 'unsupported' else status
        return {'outcome': outcome, 'category': category, 'reason': reason, 'plan': None}
    if reason.strip():
        raise StrictPlanError('accepted responses must have an empty reason')
    if not tasks:
        raise StrictPlanError('accepted plans must contain at least one task')
    if not isinstance(robot_ids, (list, tuple)) or not robot_ids or any(
            not isinstance(name, str) or not name for name in robot_ids):
        raise StrictPlanError('the selected fleet must contain configured robot identities')

    task_fields = {'id', 'target', 'type', 'depends_on'}
    task_ids, target_ids = set(), set()
    normalized = []
    for index, item in enumerate(tasks):
        if not isinstance(item, dict):
            raise StrictPlanError(f'task {index} must be an object')
        if set(item)-({'priority'} | task_fields) or not task_fields <= set(item):
            raise StrictPlanError(f'task {index} has missing or unexpected fields')
        task_id, reference = item['id'], item['target']
        if (not isinstance(task_id, str) or
                re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_.-]{0,63}', task_id) is None):
            raise StrictPlanError(f'task {index} has an invalid id')
        if task_id in task_ids:
            raise StrictPlanError(f'duplicate task id {task_id!r}')
        task_ids.add(task_id)
        if not isinstance(reference, str):
            raise StrictPlanError(f'task {task_id} target must be a configured target_id or marker_id string')
        target = _resolve_target(reference, catalog)
        if target is None:
            raise StrictPlanError(f'task {task_id} references unknown target {reference!r}')
        if target in target_ids:
            raise StrictPlanError(f'duplicate or conflicting tasks for target {target!r}')
        target_ids.add(target)
        kind = item['type']
        if not isinstance(kind, str) or kind not in TASK_TYPES:
            raise StrictPlanError(f'task {task_id} has an unsupported rescue type')
        if kind != catalog[target]['type']:
            raise StrictPlanError(f'task {task_id} type {kind!r} conflicts with configured type '
                                  f'{catalog[target]["type"]!r} for {target}')
        depends = item['depends_on']
        if not isinstance(depends, list) or any(not isinstance(value, str) for value in depends):
            raise StrictPlanError(f'task {task_id} depends_on must be a list of task ids')
        if len(set(depends)) != len(depends) or task_id in depends:
            raise StrictPlanError(f'task {task_id} has duplicate or self dependencies')
        priority = item.get('priority', 0)
        if type(priority) is not int:
            raise StrictPlanError(f'task {task_id} priority must be an integer')
        normalized.append({'id': task_id, 'target': target, 'type': kind,
                           'depends_on': list(depends), 'priority': priority})

    for task in normalized:
        unknown = set(task['depends_on'])-task_ids
        if unknown:
            raise StrictPlanError(f'task {task["id"]} has unknown prerequisites {sorted(unknown)}')
    validated = validate_plan({'tasks': normalized}, catalog, len(robot_ids))
    if not validated['valid'] or validated['rejected'] or validated['warnings'] or len(validated['tasks']) != len(tasks):
        details = [item['reason'] for item in validated['rejected']]
        details.extend(validated['warnings'])
        raise StrictPlanError('; '.join(details) or validated['reason'] or 'plan validation failed')
    return {'outcome': 'accepted', 'category': 'accepted', 'reason': '',
            'plan': validated}


def extract_json(text):
    """Parse the first JSON object or array in an LLM reply (tolerates code fences and prose)."""
    if isinstance(text, (dict, list)):
        return text
    text = re.sub(r'<think>.*?</think>', '', text or '', flags=re.DOTALL).strip()
    fenced = re.search(r'```(?:json)?\s*(.*?)```', text, flags=re.DOTALL)
    if fenced:
        text = fenced.group(1).strip()
    try:
        return json.loads(text)
    except json.JSONDecodeError:
        pass
    decoder = json.JSONDecoder()
    for index, character in enumerate(text):
        if character in '{[':
            try:
                return decoder.raw_decode(text[index:])[0]
            except json.JSONDecodeError:
                continue
    raise ValueError('reply contains no JSON object')


def _as_list(value):
    if value is None or value == '':
        return []
    return list(value) if isinstance(value, (list, tuple)) else [value]


def _resolve_target(reference, catalog):
    if reference is None:
        return None
    text = str(reference).strip()
    if text in catalog:
        return text
    lowered = {name.lower(): name for name in catalog}
    if text.lower() in lowered:
        return lowered[text.lower()]
    digits = re.fullmatch(r'(?:(?:marker|id|aruco)\s*#?\s*)?(\d+)', text, flags=re.IGNORECASE)
    if digits:
        for name, item in catalog.items():
            if item['marker_id'] is not None and int(item['marker_id']) == int(digits.group(1)):
                return name
    return None


def validate_plan(raw, catalog, num_robots, *, defer_fleet_size=False):
    """Turn an LLM reply into an executable plan, recording every rejection.

    Invalid items are not silently fixed: unknown targets, impossible
    cooperative tasks and their dependants are listed in ``rejected`` with a
    reason, while the remaining tasks stay executable. A dependency cycle makes
    the whole plan invalid, since no execution order can satisfy it.
    """
    if isinstance(raw, list):
        raw = {'tasks': raw}
    if not isinstance(raw, dict) or not isinstance(raw.get('tasks'), list):
        raise ValueError('expected a JSON object with a "tasks" list')
    warnings, rejected = [], []
    entries, ids = [], set()
    for index, item in enumerate(raw['tasks']):
        if not isinstance(item, dict):
            raise ValueError(f'task {index} is not an object')
        task_id = str(item.get('id') or f'task{index+1}').strip()
        while task_id in ids:
            task_id += '_'
        ids.add(task_id)
        reference = item.get('target', item.get('target_id', item.get('name')))
        depends = _as_list(item.get('depends_on', item.get('after', item.get('prerequisites'))))
        try:
            priority = int(item.get('priority', 0) or 0)
        except (TypeError, ValueError):
            priority = 0
            warnings.append(f'{task_id}: non-integer priority ignored')
        entries.append({'id': task_id, 'reference': reference, 'requested_type': item.get('type'),
                        'depends_on': [str(value).strip() for value in depends], 'priority': priority})

    # Dependencies may name task ids or targets; map both to task ids.
    by_target = {}
    for entry in entries:
        entry['target'] = _resolve_target(entry['reference'], catalog)
        if entry['target'] is not None:
            by_target.setdefault(entry['target'], entry['id'])
    alias = {}
    for entry in entries:
        if entry['target'] is not None and by_target[entry['target']] != entry['id']:
            alias[entry['id']] = by_target[entry['target']]
    reference_ids = {entry['id'] for entry in entries}

    def resolve_dependency(value):
        if value in reference_ids:
            return alias.get(value, value)
        target = _resolve_target(value, catalog)
        return by_target.get(target) if target else None

    tasks, reasons = {}, {}
    for entry in entries:
        task_id, target = entry['id'], entry['target']
        if task_id in alias:
            original = tasks.get(alias[task_id])
            if original is not None:
                # A target is rescued once per plan; keep the union of prerequisites.
                original['depends_on'].extend(
                    value for value in entry['depends_on'] if value not in original['depends_on'])
            rejected.append({'id': task_id, 'target': target,
                             'reason': f'duplicate of task {alias[task_id]}; merged'})
            continue
        if target is None:
            reasons[task_id] = f'unknown target {entry["reference"]!r}'
            continue
        kind = catalog[target]['type']
        requested = str(entry['requested_type'] or '').lower()
        if requested and CONFIG_TYPES.get(requested, requested) != kind:
            warnings.append(f'{task_id}: type {requested!r} replaced by the known type {kind!r} of {target}')
        if kind == 'cooperative' and num_robots < 2 and not defer_fleet_size:
            reasons[task_id] = f'cooperative target {target} needs two robots; {num_robots} available'
        tasks[task_id] = {'id': task_id, 'target': target, 'marker_id': catalog[target]['marker_id'],
                          'type': kind, 'depends_on': list(entry['depends_on']),
                          'priority': entry['priority']}
    for task in tasks.values():
        resolved = []
        for value in task['depends_on']:
            dependency = resolve_dependency(value)
            if dependency is None:
                if value in reasons:
                    resolved.append(value)
                else:
                    reasons.setdefault(task['id'], f'unknown prerequisite {value!r}')
            elif dependency != task['id'] and dependency not in resolved:
                resolved.append(dependency)
        task['depends_on'] = resolved

    order = topological_order({task_id: task['depends_on'] for task_id, task in tasks.items()},
                              extra=reasons)
    if order is None:
        return {'valid': False, 'reason': 'dependency cycle; no execution order exists',
                'tasks': [], 'rejected': rejected + [
                    {'id': task['id'], 'target': task['target'], 'reason': 'part of a dependency cycle'}
                    for task in tasks.values()], 'warnings': warnings, 'notes': raw.get('notes', '')}
    # Rejection propagates to every task that (transitively) needs a rejected one.
    for task_id in order:
        if task_id in tasks and task_id not in reasons:
            blocked = [value for value in tasks[task_id]['depends_on'] if value in reasons]
            if blocked:
                reasons[task_id] = f'prerequisite {blocked[0]} cannot be executed'
    for task_id, reason in reasons.items():
        task = tasks.pop(task_id, None)
        rejected.append({'id': task_id, 'target': task['target'] if task else None, 'reason': reason})
    executable = [tasks[task_id] for task_id in order if task_id in tasks]
    return {'valid': bool(executable), 'reason': '' if executable else 'no executable tasks',
            'tasks': executable, 'rejected': rejected, 'warnings': warnings,
            'notes': str(raw.get('notes', '') or '')}


def topological_order(dependencies, extra=()):
    """Kahn's algorithm over ``{task: [prerequisites]}``; None when a cycle exists.

    Prerequisites listed in ``extra`` (already rejected tasks) are treated as known nodes.
    """
    nodes = set(dependencies) | {value for values in dependencies.values() for value in values
                                 if value in extra or value in dependencies}
    remaining = {node: {value for value in dependencies.get(node, ()) if value in nodes} for node in nodes}
    order = []
    ready = sorted(node for node, values in remaining.items() if not values)
    while ready:
        node = ready.pop(0)
        order.append(node)
        for other, values in remaining.items():
            if node in values:
                values.discard(node)
                if not values and other not in order and other not in ready:
                    ready.append(other)
        ready.sort()
    return order if len(order) == len(nodes) else None
