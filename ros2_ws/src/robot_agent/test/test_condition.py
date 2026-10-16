"""Tests for CONDITION steps."""

import pytest

from robot_agent.dispatcher import WorkflowDispatcher
from robot_agent.models import StepRequest, StepResult, StepStatus, WorkflowContext
from robot_agent.registry import StepRegistry
from robot_agent.steps.condition import ConditionStep


def invoke(action, params, context=None, sleep_fn=lambda _: None):
    registry = StepRegistry()
    registry.register(ConditionStep(sleep_fn=sleep_fn))
    dispatcher = WorkflowDispatcher(registry)
    context = context or WorkflowContext("wf-01")
    result = dispatcher.dispatch(StepRequest("step-cond", "CONDITION", action, params), context)
    return result, context


@pytest.mark.parametrize("operator,left,right,expected", [
    ("EQ", 3, 3, True), ("NE", 3, 4, True),
    ("GT", 3, 2, True), ("GTE", 3, 3, True),
    ("LT", 3, 4, True), ("LTE", 3, 3, True),
    ("IN", "FIRE", ["FIRE", "MOTION"], True),
    ("NOT_IN", "OTHER", ["FIRE", "MOTION"], True),
    ("GT", 3, 5, False), ("EQ", True, 1, False),
])
def test_check_if_operators(operator, left, right, expected):
    context = WorkflowContext("wf-01", data={"measure": left})
    result, _ = invoke("CHECK_IF", {
        "left_operand": "measure", "operator": operator,
        "right_operand": right, "on_true": "step-alert", "on_false": "step-next",
    }, context)
    assert result.status == StepStatus.SUCCEEDED
    assert result.output["condition_met"] is expected
    assert result.output["next_step_id"] == ("step-alert" if expected else "step-next")
    assert context.get_result("step-cond") == result


def test_check_if_reads_previous_step_output():
    context = WorkflowContext("wf-01")
    context.record_result(StepResult.success("sense-01", {"temperature": 63.5}))
    result, _ = invoke("CHECK_IF", {
        "left_operand": "steps.sense-01.output.temperature", "operator": "GTE",
        "right_operand": 60, "on_true": "alert", "on_false": "done",
    }, context)
    assert result.output["next_step_id"] == "alert"


@pytest.mark.parametrize("params,error", [
    ({"operator": "EQ", "right_operand": 1, "on_true": "a", "on_false": "b"}, "left_operand"),
    (
        {
            'left_operand': 'x',
            'operator': 'EXEC',
            'right_operand': 1,
            'on_true': 'a',
            'on_false': 'b',
        },
        'operator',
    ),
    (
        {
            'left_operand': 'x',
            'operator': 'GT',
            'right_operand': '1',
            'on_true': 'a',
            'on_false': 'b',
        },
        'numeric',
    ),
    (
        {
            'left_operand': 'x',
            'operator': 'IN',
            'right_operand': 3,
            'on_true': 'a',
            'on_false': 'b',
        },
        'array',
    ),
    (
        {
            'left_operand': 'unknown',
            'operator': 'EQ',
            'right_operand': 1,
            'on_true': 'a',
            'on_false': 'b',
        },
        'Unknown',
    ),
])
def test_check_if_validation(params, error):
    result, _ = invoke("CHECK_IF", params, WorkflowContext("wf-01", data={"x": 3}))
    assert result.status == StepStatus.FAILED
    assert error.lower() in result.error.lower()


def test_wait_and_reason():
    delays = []
    result, _ = invoke("WAIT", {"duration_seconds": 2, "reason": "DELAY"}, sleep_fn=delays.append)
    assert result.status == StepStatus.SUCCEEDED
    assert delays == [2]
    assert result.output["duration_seconds"] == 2


@pytest.mark.parametrize("params", [
    {}, {"duration_seconds": 0}, {"duration_seconds": -1},
    {"duration_seconds": True}, {"duration_seconds": 1.5},
    {"duration_seconds": 1, "reason": "OTHER"},
])
def test_wait_rejects_invalid_params(params):
    result, _ = invoke("WAIT", params)
    assert result.status == StepStatus.FAILED


def test_unsupported_action():
    result, _ = invoke("UNKNOWN", {})
    assert result.status == StepStatus.FAILED
