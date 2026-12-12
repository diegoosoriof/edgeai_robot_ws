"""LLM reply parsing and structured-plan validation (Rulebook 6.6-6.8)."""

from pathlib import Path

import pytest

from edgeai_rescue.configuration import load_mission_config
from edgeai_rescue.mission_plan import build_messages, extract_json, target_catalog, validate_plan


PACKAGE = Path(__file__).resolve().parents[1]
CATALOG = {
    'T1': {'name': 'T1', 'marker_id': 11, 'type': 'normal'},
    'T2': {'name': 'T2', 'marker_id': 12, 'type': 'normal'},
    'T3': {'name': 'T3', 'marker_id': 13, 'type': 'normal'},
    'TC1': {'name': 'TC1', 'marker_id': 21, 'type': 'cooperative'},
}
RULEBOOK_EXAMPLE = {'tasks': [
    {'id': 't2', 'target': 'T2', 'type': 'normal', 'depends_on': []},
    {'id': 't1', 'target': 'T1', 'type': 'normal', 'depends_on': ['t2']},
    {'id': 't3', 'target': 'T3', 'type': 'normal', 'depends_on': ['t2']},
    {'id': 'tc1', 'target': 'TC1', 'type': 'cooperative', 'depends_on': ['t1', 't3']},
]}


def by_id(plan):
    return {task['id']: task for task in plan['tasks']}


def test_rulebook_example_becomes_a_topologically_ordered_task_graph():
    plan = validate_plan(RULEBOOK_EXAMPLE, CATALOG, 2)
    assert plan['valid'] and not plan['rejected'] and not plan['warnings']
    order = [task['id'] for task in plan['tasks']]
    assert order.index('t2') < order.index('t1') < order.index('tc1')
    assert order.index('t3') < order.index('tc1')
    assert by_id(plan)['tc1']['depends_on'] == ['t1', 't3']
    assert by_id(plan)['tc1']['type'] == 'cooperative' and by_id(plan)['tc1']['marker_id'] == 21


def test_lenient_references_aliases_and_known_types():
    raw = [{'target': 'marker 12'}, {'target': 't1', 'after': 'T2', 'type': 'cooperative'},
           {'target': '21', 'prerequisites': ['task2']}]
    plan = validate_plan(raw, CATALOG, 2)
    tasks = by_id(plan)
    assert [tasks[name]['target'] for name in ('task1', 'task2', 'task3')] == ['T2', 'T1', 'TC1']
    assert tasks['task2']['depends_on'] == ['task1'] and tasks['task3']['depends_on'] == ['task2']
    # The target registry, not the LLM, decides how many robots a target needs.
    assert tasks['task2']['type'] == 'normal' and plan['warnings']


def test_unknown_targets_are_rejected_with_their_dependants_and_the_rest_runs():
    raw = {'tasks': [{'id': 'a', 'target': 'T9'}, {'id': 'b', 'target': 'T1', 'depends_on': ['a']},
                     {'id': 'c', 'target': 'T2', 'depends_on': ['b']}, {'id': 'd', 'target': 'T3'}]}
    plan = validate_plan(raw, CATALOG, 2)
    assert [task['id'] for task in plan['tasks']] == ['d']
    reasons = {item['id']: item['reason'] for item in plan['rejected']}
    assert 'unknown target' in reasons['a']
    assert 'prerequisite a' in reasons['b'] and 'prerequisite b' in reasons['c']


def test_cycles_invalidate_the_plan_and_cooperation_needs_two_robots():
    cycle = {'tasks': [{'id': 'a', 'target': 'T1', 'depends_on': ['b']},
                       {'id': 'b', 'target': 'T2', 'depends_on': ['a']}]}
    plan = validate_plan(cycle, CATALOG, 2)
    assert not plan['valid'] and 'cycle' in plan['reason'] and not plan['tasks']
    plan = validate_plan(RULEBOOK_EXAMPLE, CATALOG, 1)
    assert plan['valid'] and 'tc1' not in by_id(plan)
    assert 'needs two robots' in {item['id']: item['reason'] for item in plan['rejected']}['tc1']


def test_duplicate_targets_are_merged():
    raw = {'tasks': [{'id': 'a', 'target': 'T1'}, {'id': 'b', 'target': 'T2'},
                     {'id': 'c', 'target': 'T1', 'depends_on': ['b']},
                     {'id': 'd', 'target': 'T3', 'depends_on': ['c']}]}
    plan = validate_plan(raw, CATALOG, 2)
    tasks = by_id(plan)
    assert set(tasks) == {'a', 'b', 'd'}
    assert tasks['a']['depends_on'] == ['b'] and tasks['d']['depends_on'] == ['a']


@pytest.mark.parametrize('reply', [
    '{"tasks": []}',
    'Sure! Here is the plan:\n```json\n{"tasks": []}\n```',
    '<think>T1 first?</think>The plan is {"tasks": []} as requested.',
])
def test_json_is_extracted_from_typical_llm_replies(reply):
    assert extract_json(reply) == {'tasks': []}


def test_no_json_and_empty_plans_are_reported():
    with pytest.raises(ValueError):
        extract_json('I cannot help with that.')
    with pytest.raises(ValueError):
        validate_plan({'plan': []}, CATALOG, 2)
    assert validate_plan({'tasks': []}, CATALOG, 2)['reason'] == 'no executable tasks'


def test_prompt_lists_the_configured_targets_and_robot_count():
    config = load_mission_config(PACKAGE/'config/mission.yaml', PACKAGE.parent/'edgeai_robot_description')
    catalog = target_catalog(config)
    assert catalog['S1']['type'] == 'normal' and catalog['C1']['type'] == 'cooperative'
    messages = build_messages('Rescue S1, then C1.', catalog, 2)
    assert messages[0]['role'] == 'system' and 'depends_on' in messages[0]['content']
    assert 'S1: type=normal, marker_id=1' in messages[1]['content']
    assert 'Configured robot count: 2' in messages[1]['content']
    assert 'Live availability is not known' in messages[1]['content']
