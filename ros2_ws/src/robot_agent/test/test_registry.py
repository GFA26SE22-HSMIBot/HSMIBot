import pytest

from robot_agent.models import StepRequest, StepResult, WorkflowContext
from robot_agent.registry import StepRegistry
from robot_agent.steps.base import BaseStep


class FakeNavigateStep(BaseStep):

    @property
    def step_type(self) -> str:
        return "NAVIGATE"

    def execute(
        self,
        request: StepRequest,
        context: WorkflowContext,
    ) -> StepResult:
        return StepResult.success(
            step_id=request.step_id,
            output={"fake": True},
        )


def test_register_and_get_step():
    registry = StepRegistry()
    navigate_step = FakeNavigateStep()

    registry.register(navigate_step)

    assert registry.get("NAVIGATE") is navigate_step


def test_step_type_lookup_is_case_insensitive():
    registry = StepRegistry()
    navigate_step = FakeNavigateStep()

    registry.register(navigate_step)

    assert registry.get("navigate") is navigate_step


def test_supported_step_types():
    registry = StepRegistry()
    registry.register(FakeNavigateStep())

    assert registry.supported_step_types() == ["NAVIGATE"]


def test_duplicate_registration_is_rejected():
    registry = StepRegistry()

    registry.register(FakeNavigateStep())

    with pytest.raises(ValueError):
        registry.register(FakeNavigateStep())


def test_unknown_step_type_is_rejected():
    registry = StepRegistry()

    with pytest.raises(KeyError):
        registry.get("NOTIFY")
