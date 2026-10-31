"""Hardware stubs for simulation. Not wired into the real effects agent.

READ_ENVIRONMENT and PLAY_AUDIO stay off the REAL_ROBOT path. Simulation launch
can start these nodes later without opening Arduino or WonderEcho I2C.
"""

from __future__ import annotations

from robot_agent.adapters.environment import EnvironmentAdapter, EnvironmentSample


class SimEnvironmentAdapter(EnvironmentAdapter):
    """Deterministic indoor sample. Never talks to /dev/arduino."""

    def read_sample(self) -> EnvironmentSample:
        return EnvironmentSample(
            mq2_raw=80,
            mq135_raw=100,
            temperature_c=24.0,
            humidity_pct=50.0,
            uptime_ms=0,
        )

    def close(self) -> None:
        return None


def log_tts(text: str) -> dict:
    return {'mode': 'TTS', 'backend': 'SIMULATION_STUB', 'content': text}
