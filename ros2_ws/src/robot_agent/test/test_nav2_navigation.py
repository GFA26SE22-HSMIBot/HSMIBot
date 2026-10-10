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
        speed_limit_applied=False,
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
        lambda goal, future, speed_limit_applied: watched.append(
            (goal, future, speed_limit_applied)
        ),
    )

    result_future = FakeFuture()

    result = adapter._handle_navigation_timeout(
        goal_handle=goal_handle,
        result_future=result_future,
        feedback_data={},
        started_at=100.0,
        timeout_seconds=10.0,
        speed_limit_applied=False,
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
        lambda goal, future, speed_limit_applied: watched.append(
            (goal, future, speed_limit_applied)
        ),
    )

    result_future = FakeFuture()

    result = adapter._handle_navigation_timeout(
        goal_handle=goal_handle,
        result_future=result_future,
        feedback_data={},
        started_at=100.0,
        timeout_seconds=10.0,
        speed_limit_applied=False,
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


def test_publish_speed_limit_uses_absolute_meters_per_second():
    published = []

    class FakeStamp:
        def to_msg(self):
            from builtin_interfaces.msg import Time
            return Time()

    class FakeClock:
        def now(self):
            return FakeStamp()

    class FakeNode:
        def get_clock(self):
            return FakeClock()

    class FakePublisher:
        def publish(self, message):
            published.append(message)

    adapter = Nav2NavigationAdapter.__new__(
        Nav2NavigationAdapter
    )
    adapter._node = FakeNode()
    adapter._speed_limit_publisher = FakePublisher()

    adapter._publish_speed_limit(0.1)

    assert len(published) == 1
    assert published[0].percentage is False
    assert published[0].speed_limit == 0.1


def test_reset_speed_limit_publishes_zero():
    published = []

    adapter = Nav2NavigationAdapter.__new__(
        Nav2NavigationAdapter
    )

    adapter._publish_speed_limit = (
        lambda value: published.append(value)
    )

    adapter._reset_speed_limit()

    assert published == [0.0]


def test_confirmed_timeout_resets_applied_speed_limit(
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

    resets = []
    monkeypatch.setattr(
        adapter,
        "_reset_speed_limit",
        lambda: resets.append(True),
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
        speed_limit_applied=True,
    )

    assert result.timed_out is True
    assert result.data["cancel_confirmed"] is True
    assert resets == [True]


def test_uncertain_timeout_does_not_reset_speed_limit_early(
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

    resets = []
    monkeypatch.setattr(
        adapter,
        "_reset_speed_limit",
        lambda: resets.append(True),
    )

    watched = []

    monkeypatch.setattr(
        adapter,
        "_watch_goal_completion",
        lambda goal, future, speed_limit_applied: (
            watched.append(
                (goal, future, speed_limit_applied)
            )
        ),
    )

    result_future = FakeFuture()

    result = adapter._handle_navigation_timeout(
        goal_handle=goal_handle,
        result_future=result_future,
        feedback_data={},
        started_at=100.0,
        timeout_seconds=10.0,
        speed_limit_applied=True,
    )

    assert result.timed_out is True

    # Critical safety property:
    # do not remove the speed limit while the old goal
    # may still be executing.
    assert resets == []

    assert len(watched) == 1
    assert watched[0][2] is True
