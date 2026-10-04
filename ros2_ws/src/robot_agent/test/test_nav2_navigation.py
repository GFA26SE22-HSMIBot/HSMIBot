import threading
from types import SimpleNamespace

from action_msgs.msg import GoalStatus

from robot_agent.adapters.nav2_navigation import (
    Nav2NavigationAdapter,
)


class FakeFuture:
    def __init__(self, result=None):
        self._result = result

    def result(self):
        return self._result


class FakeGoalHandle:
    def __init__(self, cancel_response):
        self.cancel_response = cancel_response
        self.cancel_calls = 0

    def cancel_goal_async(self):
        self.cancel_calls += 1
        return FakeFuture(self.cancel_response)


def make_adapter(goal_handle):
    adapter = Nav2NavigationAdapter.__new__(
        Nav2NavigationAdapter
    )

    adapter._action_name = "/navigate_to_pose"
    adapter._cancel_timeout = 5.0
    adapter._goal_lock = threading.Lock()
    adapter._current_goal_handle = goal_handle

    return adapter


def test_timeout_cancel_is_confirmed_when_goal_finishes_canceled(
    monkeypatch,
):
    cancel_response = SimpleNamespace(
        goals_canceling=[object()]
    )
    goal_handle = FakeGoalHandle(cancel_response)

    adapter = make_adapter(goal_handle)

    waits = iter([True, True])
    monkeypatch.setattr(
        adapter,
        "_wait_future",
        lambda future, timeout: next(waits),
    )

    result_future = FakeFuture(
        SimpleNamespace(
            status=GoalStatus.STATUS_CANCELED
        )
    )

    result = adapter._handle_navigation_timeout(
        goal_handle=goal_handle,
        result_future=result_future,
        feedback_data={},
        started_at=100.0,
        timeout_seconds=10.0,
    )

    assert result.success is False
    assert result.timed_out is True
    assert result.canceled is False

    assert goal_handle.cancel_calls == 1

    assert result.data["cancel_requested"] is True
    assert result.data["cancel_accepted"] is True
    assert result.data["cancel_confirmed"] is True
    assert result.data["status"] == GoalStatus.STATUS_CANCELED

    assert adapter._current_goal_handle is None


def test_timeout_records_unconfirmed_goal_if_cancel_response_times_out(
    monkeypatch,
):
    goal_handle = FakeGoalHandle(
        cancel_response=None
    )

    adapter = make_adapter(goal_handle)

    monkeypatch.setattr(
        adapter,
        "_wait_future",
        lambda future, timeout: False,
    )

    watched = []

    monkeypatch.setattr(
        adapter,
        "_watch_goal_completion",
        lambda goal, future: watched.append(
            (goal, future)
        ),
    )

    result_future = FakeFuture()

    result = adapter._handle_navigation_timeout(
        goal_handle=goal_handle,
        result_future=result_future,
        feedback_data={},
        started_at=100.0,
        timeout_seconds=10.0,
    )

    assert result.success is False
    assert result.timed_out is True

    assert result.data["cancel_requested"] is True
    assert result.data["cancel_accepted"] is False
    assert result.data["cancel_confirmed"] is False

    assert (
        result.data["cancel_response_timed_out"]
        is True
    )
    assert (
        result.data["goal_may_still_be_active"]
        is True
    )

    assert len(watched) == 1

    # Keep the guard until the real goal eventually ends.
    assert adapter._current_goal_handle is goal_handle


def test_timeout_records_unconfirmed_goal_if_final_state_times_out(
    monkeypatch,
):
    cancel_response = SimpleNamespace(
        goals_canceling=[object()]
    )
    goal_handle = FakeGoalHandle(cancel_response)

    adapter = make_adapter(goal_handle)

    waits = iter([True, False])

    monkeypatch.setattr(
        adapter,
        "_wait_future",
        lambda future, timeout: next(waits),
    )

    watched = []

    monkeypatch.setattr(
        adapter,
        "_watch_goal_completion",
        lambda goal, future: watched.append(
            (goal, future)
        ),
    )

    result_future = FakeFuture()

    result = adapter._handle_navigation_timeout(
        goal_handle=goal_handle,
        result_future=result_future,
        feedback_data={},
        started_at=100.0,
        timeout_seconds=10.0,
    )

    assert result.success is False
    assert result.timed_out is True

    assert result.data["cancel_requested"] is True
    assert result.data["cancel_accepted"] is True
    assert result.data["cancel_confirmed"] is False

    assert (
        result.data["cancel_result_timed_out"]
        is True
    )
    assert (
        result.data["goal_may_still_be_active"]
        is True
    )

    assert len(watched) == 1

    # Do not allow another goal to replace this one yet.
    assert adapter._current_goal_handle is goal_handle
