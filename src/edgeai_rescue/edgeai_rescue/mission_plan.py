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
    return {name: {'name': name, 'marker_id': target.get('id'),
                   'type': CONFIG_TYPES.get(target.get('type'), 'normal')}
            for name, target in config['targets'].items()}


SYSTEM_PROMPT = """You are the mission interpreter of a multi-robot search-and-rescue system.
Convert the operator's natural-language instruction into a structured mission plan.

You decide WHAT must be done and in which order. You never choose robots, paths or motions;
the multi-robot coordinator assigns robots automatically.

Task types:
- "normal": one robot reaches the target's rescue zone and stays there.
- "cooperative": two robots occupy the target's two rescue zones simultaneously.
Use the type listed for each known target.

Reply with ONLY one JSON object, no prose, using this schema:
{
  "tasks": [
    {"id": "<short unique id>", "target": "<known target name>", "type": "normal|cooperative",
     "depends_on": ["<ids of tasks that must be COMPLETED before this one starts>"],
     "priority": <integer, higher = more urgent, default 0>}
  ],
  "notes": "<one short sentence about ambiguities or constraints you could not encode>"
}

Rules:
- One task per target to rescue. Only include targets the instruction asks for;
  "all targets"/"everyone" means every known target.
- Encode "after X", "once X is done", "then", "finally" as depends_on edges.
- Tasks that may happen at the same time ("and", "meanwhile", "in parallel") get no edge between them.
- Use priority only for soft preferences ("urgent", "first if possible") that are not strict ordering.
- If the instruction names a target that is not in the known list, still include it with that
  name; the system will reject it and report why.
- Never invent dependencies that the instruction does not imply.

Example (target names here are illustrative only):
Instruction: "First rescue T2. After T2 is completed, rescue T1 and T3. Finally, after both T1 and T3
are completed, use two robots to cooperatively rescue TC1."
{"tasks": [
  {"id": "t2", "target": "T2", "type": "normal", "depends_on": [], "priority": 0},
  {"id": "t1", "target": "T1", "type": "normal", "depends_on": ["t2"], "priority": 0},
  {"id": "t3", "target": "T3", "type": "normal", "depends_on": ["t2"], "priority": 0},
  {"id": "tc1", "target": "TC1", "type": "cooperative", "depends_on": ["t1", "t3"], "priority": 0}
], "notes": ""}"""


def build_messages(instruction, catalog, num_robots, context=None):
    """Chat messages (OpenAI format) for one instruction."""
    lines = [f'- {name}: type={item["type"]}, marker_id={item["marker_id"]}'
             for name, item in catalog.items()]
    user = (f'Known targets:\n' + '\n'.join(lines) +
            f'\n\nAvailable robots: {num_robots}' +
            (f'\nCurrent state: {json.dumps(context, sort_keys=True)}' if context else '') +
            f'\n\nInstruction: "{instruction.strip()}"\n\nReturn the JSON mission plan.')
    return [{'role': 'system', 'content': SYSTEM_PROMPT}, {'role': 'user', 'content': user}]


def repair_message(errors):
    return {'role': 'user', 'content': 'Your previous reply could not be used: ' + '; '.join(errors) +
            '. Reply again with ONLY the corrected JSON object.'}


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


def validate_plan(raw, catalog, num_robots):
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
        if kind == 'cooperative' and num_robots < 2:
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
