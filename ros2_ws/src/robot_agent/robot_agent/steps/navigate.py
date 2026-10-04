from __future__ import annotations

import math
from typing import Any, Dict

from robot_agent.adapters.navigation import NavigationAdapter
from robot_agent.models import StepRequest, StepResult, WorkflowContext
from robot_agent.steps.base import BaseStep


class NavigateStep(BaseStep):
    """Workflow step responsible for robot navigation actions."""

    MOVE_TO_POINT = "MOVE_TO_POINT"

    def __init__(self, navigation: NavigationAdapter) -> None:
        self._navigation = navigation

    @property
    def step_type(self) -> str:
        return "NAVIGATE"

    def execute(
        self,
        request: StepRequest,
        context: WorkflowContext,
    ) -> StepResult:
        action = request.action.strip().upper()

        if action == self.MOVE_TO_POINT:
            return self._move_to_point(request)

        return StepResult.failure(
            step_id=request.step_id,
            error=f"Unsupported NAVIGATE action '{request.action}'",
        )

    def _move_to_point(self, request: StepRequest) -> StepResult:
        try:
            x = self._required_number(request.params, "x")
            y = self._required_number(request.params, "y")
            yaw = self._required_number(request.params, "yaw")
            frame_id = self._frame_id(request.params)
        except ValueError as exc:
            return StepResult.failure(
                step_id=request.step_id,
                error=str(exc),
            )

        target = {
            "x": x,
            "y": y,
            "yaw": yaw,
            "frame_id": frame_id,
        }

        navigation_result = self._navigation.move_to_point(
            x=x,
            y=y,
            yaw=yaw,
            frame_id=frame_id,
        )

        output = {
            "action": self.MOVE_TO_POINT,
            "target": target,
            "navigation": navigation_result.data,
        }

        if navigation_result.success:
            if navigation_result.message:
                output["message"] = navigation_result.message

            return StepResult.success(
                step_id=request.step_id,
                output=output,
            )

        if navigation_result.canceled:
            if navigation_result.message:
                output["message"] = navigation_result.message

            return StepResult.canceled(
                step_id=request.step_id,
                error=navigation_result.message,
                output=output,
            )

        return StepResult.failure(
            step_id=request.step_id,
            error=navigation_result.message or "Navigation failed",
            output=output,
        )

    @staticmethod
    def _required_number(
        params: Dict[str, Any],
        name: str,
    ) -> float:
        if name not in params:
            raise ValueError(
                f"Missing required NAVIGATE parameter '{name}'"
            )

        value = params[name]

        # bool is a subclass of int in Python, but True/False are not
        # valid navigation coordinates.
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(
                f"NAVIGATE parameter '{name}' must be a number"
            )

        value = float(value)

        if not math.isfinite(value):
            raise ValueError(
                f"NAVIGATE parameter '{name}' must be finite"
            )

        return value

    @staticmethod
    def _frame_id(params: Dict[str, Any]) -> str:
        frame_id = params.get("frame_id", "map")

        if not isinstance(frame_id, str) or not frame_id.strip():
            raise ValueError(
                "NAVIGATE parameter 'frame_id' must be a non-empty string"
            )

        return frame_id.strip()
