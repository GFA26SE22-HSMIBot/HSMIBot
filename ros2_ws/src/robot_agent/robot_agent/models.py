from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
from typing import Any, Dict, Optional


class StepStatus(str, Enum):
    """Lifecycle status of a workflow step."""

    PENDING = "PENDING"
    RUNNING = "RUNNING"
    SUCCEEDED = "SUCCEEDED"
    FAILED = "FAILED"
    CANCELED = "CANCELED"


@dataclass
class StepRequest:
    """A single workflow step that should be executed by the robot."""

    step_id: str
    step_type: str
    action: str
    params: Dict[str, Any] = field(default_factory=dict)

    @classmethod
    def from_dict(cls, payload: Dict[str, Any]) -> "StepRequest":
        """Create a StepRequest from a backend/workflow JSON object."""
        step_id = payload.get("step_id")
        step_type = payload.get("type")
        action = payload.get("action")
        params = payload.get("params", {})

        if not isinstance(step_id, str) or not step_id.strip():
            raise ValueError("step_id must be a non-empty string")

        if not isinstance(step_type, str) or not step_type.strip():
            raise ValueError("type must be a non-empty string")

        if not isinstance(action, str) or not action.strip():
            raise ValueError("action must be a non-empty string")

        if not isinstance(params, dict):
            raise ValueError("params must be an object/dict")

        return cls(
            step_id=step_id.strip(),
            step_type=step_type.strip(),
            action=action.strip(),
            params=params,
        )


@dataclass
class StepResult:
    """Result returned after a step has been executed."""

    step_id: str
    status: StepStatus
    output: Dict[str, Any] = field(default_factory=dict)
    error: Optional[str] = None

    @classmethod
    def success(
        cls,
        step_id: str,
        output: Optional[Dict[str, Any]] = None,
    ) -> "StepResult":
        return cls(
            step_id=step_id,
            status=StepStatus.SUCCEEDED,
            output=output or {},
            error=None,
        )

    @classmethod
    def canceled(
        cls,
        step_id: str,
        error: Optional[str] = None,
        output: Optional[Dict[str, Any]] = None,
    ) -> "StepResult":
        return cls(
            step_id=step_id,
            status=StepStatus.CANCELED,
            output=output or {},
            error=error,
        )

    @classmethod
    def failure(
        cls,
        step_id: str,
        error: str,
        output: Optional[Dict[str, Any]] = None,
    ) -> "StepResult":
        return cls(
            step_id=step_id,
            status=StepStatus.FAILED,
            output=output or {},
            error=error,
        )

    def to_dict(self) -> Dict[str, Any]:
        """Convert the result to a JSON-friendly dictionary."""
        return {
            "step_id": self.step_id,
            "status": self.status.value,
            "output": self.output,
            "error": self.error,
        }


@dataclass
class WorkflowContext:
    """Runtime state shared between steps of one workflow."""

    workflow_id: str
    data: Dict[str, Any] = field(default_factory=dict)
    results: Dict[str, StepResult] = field(default_factory=dict)

    def set(self, key: str, value: Any) -> None:
        self.data[key] = value

    def get(self, key: str, default: Any = None) -> Any:
        return self.data.get(key, default)

    def record_result(self, result: StepResult) -> None:
        self.results[result.step_id] = result

    def get_result(self, step_id: str) -> Optional[StepResult]:
        return self.results.get(step_id)
