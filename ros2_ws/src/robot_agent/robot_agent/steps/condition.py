"""CONDITION workflow actions: CHECK_IF and WAIT."""

from __future__ import annotations

import math
import time
from typing import Any, Callable

from robot_agent.models import StepRequest, StepResult, WorkflowContext
from robot_agent.steps.base import BaseStep


class ConditionStep(BaseStep):
    """Evaluate workflow conditions or wait before the next step."""

    OPERATORS = {"EQ", "NE", "GT", "GTE", "LT", "LTE", "IN", "NOT_IN"}
    REASONS = {"CAMERA_STABILIZATION", "USER_INSPECTION", "DELAY"}

    def __init__(self, sleep_fn: Callable[[float], None] = time.sleep):
        self._sleep = sleep_fn

    @property
    def step_type(self) -> str:
        """Return the registered workflow step type."""
        return "CONDITION"

    def execute(
        self, request: StepRequest, context: WorkflowContext
    ) -> StepResult:
        """Execute a condition action with strict input validation."""
        try:
            action = request.action.strip().upper()
            if action == "CHECK_IF":
                return self._check_if(request, context)
            if action == "WAIT":
                return self._wait(request)
            raise ValueError(
                f"Unsupported CONDITION action '{request.action}'"
            )
        except (ValueError, TypeError, KeyError) as exc:
            return StepResult.failure(request.step_id, str(exc))

    @staticmethod
    def _required_string(params: dict, name: str) -> str:
        value = params.get(name)
        if not isinstance(value, str) or not value.strip():
            raise ValueError(f"{name} must be a non-empty string")
        return value.strip()

    @staticmethod
    def _resolve(reference: str, context: WorkflowContext) -> Any:
        """
        Resolve 'data.key' or 'steps.<step_id>.output.<key>' paths.

        Unprefixed identifiers resolve to context.data keys. Dotted data keys
        are supported through 'data.'; no expression evaluation is performed.
        """
        if reference.startswith("steps."):
            parts = reference.split(".")
            if len(parts) < 4 or parts[2] != "output":
                raise ValueError(
                    "Step reference must use steps.<step_id>.output.<field>"
                )
            step = context.get_result(parts[1])
            if step is None:
                raise ValueError(f"Unknown prior step '{parts[1]}'")
            value = step.output
            keys = parts[3:]
        else:
            name = reference[5:] if reference.startswith("data.") else reference
            if not name or name not in context.data:
                raise ValueError(f"Unknown workflow variable '{name}'")
            value = context.data[name]
            keys = []
        for key in keys:
            if not isinstance(value, dict) or key not in value:
                raise ValueError(f"Missing field '{key}' in '{reference}'")
            value = value[key]
        return value

    @staticmethod
    def _compare(left: Any, operator: str, right: Any) -> bool:
        if operator in {"EQ", "NE"}:
            # In Python, True == 1; keep JSON booleans and numbers distinct.
            equal = (type(left) is type(right) and left == right)
            if (
                isinstance(left, (int, float))
                and not isinstance(left, bool)
                and isinstance(right, (int, float))
                and not isinstance(right, bool)
            ):
                equal = left == right
            return equal if operator == "EQ" else not equal
        if operator in {"GT", "GTE", "LT", "LTE"}:
            if not all(
                isinstance(v, (int, float))
                and not isinstance(v, bool)
                and math.isfinite(v)
                for v in (left, right)
            ):
                raise ValueError(f"{operator} requires finite numeric operands")
            return {
                "GT": lambda: left > right,
                "GTE": lambda: left >= right,
                "LT": lambda: left < right,
                "LTE": lambda: left <= right,
            }[operator]()
        if not isinstance(right, (list, str)):
            raise ValueError(f"{operator} requires an array or string right_operand")
        if isinstance(right, str) and not isinstance(left, str):
            raise ValueError(f"{operator} requires a string left_operand for strings")
        found = left in right
        return found if operator == "IN" else not found

    def _check_if(
        self, request: StepRequest, context: WorkflowContext
    ) -> StepResult:
        params = request.params
        left_ref = self._required_string(params, "left_operand")
        operator = self._required_string(params, "operator").upper()
        if operator not in self.OPERATORS:
            raise ValueError(f"Unsupported CHECK_IF operator '{operator}'")
        if "right_operand" not in params:
            raise ValueError("right_operand is required")
        right = params["right_operand"]
        if (
            not isinstance(right, (str, int, float, bool, list))
            or isinstance(right, float) and not math.isfinite(right)
        ):
            raise ValueError("right_operand must be string, number, boolean or array")
        on_true = self._required_string(params, "on_true")
        on_false = self._required_string(params, "on_false")
        left = self._resolve(left_ref, context)
        matched = self._compare(left, operator, right)
        return StepResult.success(request.step_id, {
            "action": "CHECK_IF",
            "condition_met": matched,
            "next_step_id": on_true if matched else on_false,
        })

    def _wait(self, request: StepRequest) -> StepResult:
        params = request.params
        duration = params.get("duration_seconds")
        if type(duration) is not int or duration <= 0:
            raise ValueError("duration_seconds must be a positive integer")
        reason = params.get("reason", "DELAY")
        if not isinstance(reason, str) or reason not in self.REASONS:
            raise ValueError("reason must be CAMERA_STABILIZATION, USER_INSPECTION or DELAY")
        self._sleep(duration)
        return StepResult.success(request.step_id, {
            "action": "WAIT", "duration_seconds": duration, "reason": reason
        })
