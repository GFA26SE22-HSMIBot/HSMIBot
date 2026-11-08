from robot_agent.adapters.environment import (
    EnvironmentAdapter,
    EnvironmentSample,
)
from robot_agent.models import (
    StepRequest,
    StepStatus,
    WorkflowContext,
)
from robot_agent.steps.sense_and_detect import (
    SenseAndDetectStep,
)


class FakeEnvironmentAdapter(EnvironmentAdapter):
    """Return queued environment samples."""

    def __init__(self, samples):
        self.samples = list(samples)
        self.calls = 0

    def read_sample(self):
        """Return the next queued sample."""
        self.calls += 1

        if not self.samples:
            raise RuntimeError(
                "No fake sample available"
            )

        return self.samples.pop(0)


def make_sample(
    mq2=300,
    mq135=100,
    temperature=29.0,
    humidity=60.0,
    uptime=1000,
):
    """Create one fake environment sample."""
    return EnvironmentSample(
        mq2_raw=mq2,
        mq135_raw=mq135,
        temperature_c=temperature,
        humidity_pct=humidity,
        uptime_ms=uptime,
    )


def execute(
    adapter,
    params,
):
    """Execute one READ_ENVIRONMENT request."""
    step = SenseAndDetectStep(
        adapter,
        sleep_fn=lambda _: None,
    )

    return step.execute(
        StepRequest(
            step_id="sense-001",
            step_type="SENSE_AND_DETECT",
            action="READ_ENVIRONMENT",
            params=params,
        ),
        WorkflowContext(
            workflow_id="workflow-test"
        ),
    )


def test_read_environment_single_sample():
    adapter = FakeEnvironmentAdapter([
        make_sample(
            mq2=321,
            mq135=98,
            temperature=30.5,
            humidity=61.2,
        )
    ])

    result = execute(
        adapter,
        {
            "sensors": [
                "SMOKE",
                "TEMPERATURE",
            ],
        },
    )

    assert result.status == StepStatus.SUCCEEDED
    assert result.output["smoke"] == 321
    assert result.output["temperature"] == 30.5
    assert result.output["air_quality_raw"] == 98
    assert result.output["humidity"] == 61.2
    assert result.output["sample_count"] == 1


def test_sampling_uses_maximum_values():
    adapter = FakeEnvironmentAdapter([
        make_sample(
            mq2=300,
            mq135=80,
            temperature=29.0,
            humidity=60.0,
            uptime=1000,
        ),
        make_sample(
            mq2=420,
            mq135=120,
            temperature=31.5,
            humidity=64.0,
            uptime=1500,
        ),
        make_sample(
            mq2=310,
            mq135=90,
            temperature=30.0,
            humidity=62.0,
            uptime=2000,
        ),
    ])

    result = execute(
        adapter,
        {
            "sensors": [
                "SMOKE",
                "TEMPERATURE",
            ],
            "duration_seconds": 1,
            "sample_interval_ms": 500,
        },
    )

    assert result.status == StepStatus.SUCCEEDED
    assert result.output["sample_count"] == 3
    assert result.output["smoke"] == 420
    assert result.output["temperature"] == 31.5
    assert result.output["air_quality_raw"] == 120
    assert result.output["humidity"] == 64.0


def test_smoke_does_not_require_temperature():
    adapter = FakeEnvironmentAdapter([
        make_sample(
            mq2=350,
            temperature=None,
            humidity=None,
        )
    ])

    result = execute(
        adapter,
        {
            "sensors": ["SMOKE"],
        },
    )

    assert result.status == StepStatus.SUCCEEDED
    assert result.output["smoke"] == 350
    assert "temperature" not in result.output


def test_temperature_unavailable_fails():
    adapter = FakeEnvironmentAdapter([
        make_sample(
            temperature=None,
            humidity=None,
        )
    ])

    result = execute(
        adapter,
        {
            "sensors": ["TEMPERATURE"],
        },
    )

    assert result.status == StepStatus.FAILED
    assert "DHT22" in result.error


def test_duplicate_sensor_is_rejected():
    adapter = FakeEnvironmentAdapter([
        make_sample()
    ])

    result = execute(
        adapter,
        {
            "sensors": [
                "SMOKE",
                "SMOKE",
            ],
        },
    )

    assert result.status == StepStatus.FAILED
    assert "Duplicate" in result.error
    assert adapter.calls == 0


def test_unknown_sensor_is_rejected():
    adapter = FakeEnvironmentAdapter([
        make_sample()
    ])

    result = execute(
        adapter,
        {
            "sensors": ["ULTRASONIC"],
        },
    )

    assert result.status == StepStatus.FAILED
    assert "Unsupported" in result.error
    assert adapter.calls == 0


def test_empty_sensor_list_is_rejected():
    adapter = FakeEnvironmentAdapter([
        make_sample()
    ])

    result = execute(
        adapter,
        {
            "sensors": [],
        },
    )

    assert result.status == StepStatus.FAILED
    assert "at least one" in result.error
    assert adapter.calls == 0


def test_invalid_duration_is_rejected():
    adapter = FakeEnvironmentAdapter([
        make_sample()
    ])

    result = execute(
        adapter,
        {
            "sensors": ["SMOKE"],
            "duration_seconds": 0,
        },
    )

    assert result.status == StepStatus.FAILED
    assert "duration_seconds" in result.error
    assert adapter.calls == 0


def test_humidity_sensor():
    adapter = FakeEnvironmentAdapter([
        make_sample(humidity=76.8)
    ])

    result = execute(
        adapter,
        {"sensors": ["HUMIDITY"]},
    )

    assert result.status == StepStatus.SUCCEEDED
    assert result.output["humidity"] == 76.8


def test_air_quality_sensor():
    adapter = FakeEnvironmentAdapter([
        make_sample(mq135=143)
    ])

    result = execute(
        adapter,
        {"sensors": ["AIR_QUALITY"]},
    )

    assert result.status == StepStatus.SUCCEEDED
    assert result.output["air_quality_raw"] == 143


def test_all_environment_sensors():
    adapter = FakeEnvironmentAdapter([
        make_sample(
            mq2=42,
            mq135=141,
            temperature=30.9,
            humidity=76.7,
        )
    ])

    result = execute(
        adapter,
        {
            "sensors": [
                "SMOKE",
                "TEMPERATURE",
                "HUMIDITY",
                "AIR_QUALITY",
            ],
        },
    )

    assert result.status == StepStatus.SUCCEEDED
    assert result.output["smoke"] == 42
    assert result.output["temperature"] == 30.9
    assert result.output["humidity"] == 76.7
    assert result.output["air_quality_raw"] == 141


def test_humidity_unavailable_fails():
    adapter = FakeEnvironmentAdapter([
        make_sample(humidity=None)
    ])

    result = execute(
        adapter,
        {"sensors": ["HUMIDITY"]},
    )

    assert result.status == StepStatus.FAILED
    assert "DHT22 humidity" in result.error


def test_smoke_still_works_without_dht():
    adapter = FakeEnvironmentAdapter([
        make_sample(
            mq2=350,
            temperature=None,
            humidity=None,
        )
    ])

    result = execute(
        adapter,
        {"sensors": ["SMOKE"]},
    )

    assert result.status == StepStatus.SUCCEEDED
    assert result.output["smoke"] == 350


# ---- ENV-06B Fix 3: READ_ENVIRONMENT cancellation and bounded deadline ----


def _request(step_id="sense-001", params=None):
    return StepRequest(
        step_id=step_id,
        step_type="SENSE_AND_DETECT",
        action="READ_ENVIRONMENT",
        params=params or {"sensors": ["SMOKE"], "duration_seconds": 10},
    )


def _context():
    return WorkflowContext(workflow_id="workflow-test")


def test_a_cancel_stops_sampling_and_never_reports_succeeded():
    adapter = FakeEnvironmentAdapter([make_sample() for _ in range(100)])
    step = SenseAndDetectStep(adapter, sleep_fn=lambda _: None)

    reads = []
    original = adapter.read_sample

    def read_sample():
        reads.append(1)
        # A valid Gateway cancel for this exact step arrives mid-run.
        if len(reads) == 3:
            assert step.cancel("sense-001") is True
        return original()

    adapter.read_sample = read_sample
    result = step.execute(_request(), _context())

    assert result.status is StepStatus.CANCELED
    assert result.status is not StepStatus.SUCCEEDED
    assert result.error == "READ_ENVIRONMENT_CANCELED"
    assert result.output == {}
    # Sampling really stopped instead of running out the 21-sample budget.
    assert len(reads) == 3


def test_a_cancel_for_another_step_is_ignored():
    adapter = FakeEnvironmentAdapter([make_sample() for _ in range(5)])
    step = SenseAndDetectStep(adapter, sleep_fn=lambda _: None)

    def read_sample():
        assert step.cancel("some-other-step") is False
        return make_sample()

    adapter.read_sample = read_sample
    result = step.execute(
        _request(params={"sensors": ["SMOKE"], "duration_seconds": 1}),
        _context(),
    )
    assert result.status is StepStatus.SUCCEEDED


def test_cancel_outside_a_sampling_run_reports_nothing_to_cancel():
    step = SenseAndDetectStep(FakeEnvironmentAdapter([]), sleep_fn=lambda _: None)
    assert step.cancel("sense-001") is False
    # The registry is cleared after a completed run, so a late cancel is a no-op.
    adapter = FakeEnvironmentAdapter([make_sample()])
    step = SenseAndDetectStep(adapter, sleep_fn=lambda _: None)
    assert step.execute(_request(params={"sensors": ["SMOKE"]}), _context()).status is StepStatus.SUCCEEDED
    assert step.cancel("sense-001") is False


def test_a_cancel_during_the_inter_sample_wait_is_noticed_without_another_read():
    adapter = FakeEnvironmentAdapter([make_sample() for _ in range(50)])
    slept = []

    def sleep_fn(seconds):
        slept.append(seconds)
        if len(slept) == 1:
            step.cancel("sense-001")

    step = SenseAndDetectStep(adapter, sleep_fn=sleep_fn)
    result = step.execute(
        _request(params={"sensors": ["SMOKE"], "duration_seconds": 5, "sample_interval_ms": 2000}),
        _context(),
    )
    assert result.status is StepStatus.CANCELED
    assert adapter.calls == 1, "no further sample was read after the cancel"
    # A long interval is waited in bounded slices, so the cancel is acted on promptly.
    assert slept[0] <= SenseAndDetectStep.SLEEP_SLICE_SECONDS


def test_sampling_has_a_bounded_deadline_and_fails_instead_of_succeeding():
    adapter = FakeEnvironmentAdapter([make_sample() for _ in range(2000)])
    ticks = iter([0.0] + [100.0] * 2000)
    step = SenseAndDetectStep(adapter, sleep_fn=lambda _: None, clock=lambda: next(ticks))
    result = step.execute(
        _request(params={"sensors": ["SMOKE"], "duration_seconds": 10}),
        _context(),
    )
    assert result.status is StepStatus.FAILED
    assert result.error == "READ_ENVIRONMENT_DEADLINE_EXCEEDED"
    assert result.status is not StepStatus.SUCCEEDED


def test_max_aggregation_over_many_samples_is_unchanged():
    adapter = FakeEnvironmentAdapter([
        make_sample(mq2=100, mq135=10, temperature=20.0, humidity=30.0),
        make_sample(mq2=900, mq135=70, temperature=35.5, humidity=80.0),
        make_sample(mq2=400, mq135=50, temperature=25.0, humidity=55.0),
    ])
    step = SenseAndDetectStep(adapter, sleep_fn=lambda _: None)
    result = step.execute(
        _request(params={
            "sensors": ["SMOKE", "TEMPERATURE", "HUMIDITY", "AIR_QUALITY"],
            "duration_seconds": 1,
            "sample_interval_ms": 500,
        }),
        _context(),
    )
    assert result.status is StepStatus.SUCCEEDED
    assert result.output["sample_count"] == 3
    assert result.output["smoke"] == 900
    assert result.output["air_quality_raw"] == 70
    assert result.output["temperature"] == 35.5
    assert result.output["humidity"] == 80.0


def test_two_concurrent_read_environment_runs_are_refused_not_interleaved():
    adapter = FakeEnvironmentAdapter([make_sample() for _ in range(10)])
    step = SenseAndDetectStep(adapter, sleep_fn=lambda _: None)
    second = {}

    def read_sample():
        if not second:
            second["result"] = step.execute(
                _request(step_id="sense-002", params={"sensors": ["SMOKE"]}),
                _context(),
            )
        return make_sample()

    adapter.read_sample = read_sample
    first = step.execute(_request(params={"sensors": ["SMOKE"]}), _context())
    assert first.status is StepStatus.SUCCEEDED
    assert second["result"].status is StepStatus.FAILED
    assert second["result"].error == "READ_ENVIRONMENT_BUSY"
