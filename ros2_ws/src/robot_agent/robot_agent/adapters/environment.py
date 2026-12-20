"""Environment-sensor adapter contracts."""

from abc import ABC, abstractmethod
from dataclasses import dataclass, replace
from typing import Optional

from robot_agent.mq_gas.convert import GasEstimate


@dataclass(frozen=True)
class EnvironmentSample:
    """One environment snapshot reported by the Arduino.

    Optional ``mq2_gas`` / ``mq135_gas`` are Pi-side estimates (ADC→ppm). They are never
    invented by the Arduino firmware and stay ``None`` until a converter is attached.
    """

    mq2_raw: Optional[int]
    mq135_raw: Optional[int]
    temperature_c: Optional[float]
    humidity_pct: Optional[float]
    uptime_ms: int
    mq2_gas: Optional[GasEstimate] = None
    mq135_gas: Optional[GasEstimate] = None
    battery_millivolts: Optional[int] = None
    # False denotes firmware without the filtered fields; True with nulls denotes warm-up.
    filtered_mq: bool = False
    mq2_adc: Optional[int] = None
    mq135_adc: Optional[int] = None

    def with_gas(self, mq2_gas: Optional[GasEstimate], mq135_gas: Optional[GasEstimate]) -> 'EnvironmentSample':
        return replace(self, mq2_gas=mq2_gas, mq135_gas=mq135_gas)


class EnvironmentAdapter(ABC):
    """Interface used by environment-sensing workflow steps."""

    @abstractmethod
    def read_sample(self) -> EnvironmentSample:
        """Read one environment sample."""

    def close(self) -> None:
        """Release adapter resources."""
