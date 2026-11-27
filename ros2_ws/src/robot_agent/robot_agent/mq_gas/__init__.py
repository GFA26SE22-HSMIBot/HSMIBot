"""MQ-2 / MQ-135 ADC → Rs → ppm conversion (configuration-gated)."""

from robot_agent.mq_gas.convert import GasEstimate, MqConverter, load_converter

__all__ = ['GasEstimate', 'MqConverter', 'load_converter']
