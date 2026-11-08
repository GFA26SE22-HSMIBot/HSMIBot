"""Environment-sensor adapter contracts."""

from abc import ABC, abstractmethod
from dataclasses import dataclass
from typing import Optional


@dataclass(frozen=True)
class EnvironmentSample:
    """One environment snapshot reported by the Arduino."""

    mq2_raw: Optional[int]
    mq135_raw: Optional[int]
    temperature_c: Optional[float]
    humidity_pct: Optional[float]
    uptime_ms: int


class EnvironmentAdapter(ABC):
    """Interface used by environment-sensing workflow steps."""

    @abstractmethod
    def read_sample(self) -> EnvironmentSample:
        """Read one environment sample."""

    def close(self) -> None:
        """Release adapter resources."""
