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
