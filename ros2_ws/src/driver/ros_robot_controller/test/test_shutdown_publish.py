"""Offline regression tests for the RRC Lite publisher-thread shutdown race."""

import importlib.util
from pathlib import Path
from types import ModuleType, SimpleNamespace
import sys
import threading

import pytest


class FakeRCLError(RuntimeError):
    pass


class FakeInvalidHandle(RuntimeError):
    pass


def fake_module(name, **attributes):
    value = ModuleType(name)
    for key, item in attributes.items():
        setattr(value, key, item)
    return value


@pytest.fixture
def rrc_module(monkeypatch):
    alive = {'value': True}
    rclpy = fake_module('rclpy', init=lambda: None, ok=lambda: alive['value'])
    dependencies = {
        'rclpy': rclpy,
        'rclpy.node': fake_module('rclpy.node', Node=object),
        'rclpy._rclpy_pybind11': fake_module(
            'rclpy._rclpy_pybind11', RCLError=FakeRCLError, InvalidHandle=FakeInvalidHandle),
        'std_srvs': fake_module('std_srvs'),
        'std_srvs.srv': fake_module('std_srvs.srv', Trigger=object),
        'sensor_msgs': fake_module('sensor_msgs'),
        'sensor_msgs.msg': fake_module('sensor_msgs.msg', Imu=object, Joy=object),
        'std_msgs': fake_module('std_msgs'),
        'std_msgs.msg': fake_module('std_msgs.msg', UInt16=object, Bool=object),
        'ros_robot_controller.ros_robot_controller_sdk': fake_module(
            'ros_robot_controller.ros_robot_controller_sdk', Board=object,
            PacketReportKeyEvents=object),
        'ros_robot_controller.motor_watchdog': fake_module(
            'ros_robot_controller.motor_watchdog', MotorWatchdog=object),
        'ros_robot_controller_msgs': fake_module('ros_robot_controller_msgs'),
        'ros_robot_controller_msgs.srv': fake_module(
            'ros_robot_controller_msgs.srv', GetBusServoState=object, GetPWMServoState=object),
        'ros_robot_controller_msgs.msg': fake_module(
            'ros_robot_controller_msgs.msg', **{name: object for name in (
                'ButtonState', 'BuzzerState', 'MotorsState', 'BusServoState', 'LedState',
                'SetBusServoState', 'ServosPosition', 'SetPWMServoState', 'Sbus', 'OLEDState',
                'RGBStates', 'PWMServoState')}),
    }
    for name, value in dependencies.items():
        monkeypatch.setitem(sys.modules, name, value)

    source = (Path(__file__).resolve().parents[1] / 'ros_robot_controller' /
              'ros_robot_controller_node.py')
    spec = importlib.util.spec_from_file_location('_rrc_shutdown_publish_test', source)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module, alive


def fake_controller(crash):
    def unexpected(_publisher):
        raise AssertionError('the publish cycle must stop at the shutdown failure')

    return SimpleNamespace(
        running=True,
        publisher_stop=threading.Event(),
        enable_reception=True,
        button_pub=object(), joy_pub=object(), imu_pub=object(), sbus_pub=object(),
        battery_pub=object(),
        pub_button_data=crash,
        pub_joy_data=unexpected,
        pub_imu_data=unexpected,
        pub_sbus_data=unexpected,
        pub_battery_data=unexpected,
    )


@pytest.mark.parametrize('error_type', [FakeRCLError, FakeInvalidHandle])
def test_context_shutdown_before_cleanup_stops_rrc_publish_thread(rrc_module, error_type):
    """Reproduce pub_callback -> pub.publish after SIGINT, before finally begins cleanup."""
    module, alive = rrc_module
    calls = []

    def crash(_publisher):
        calls.append('publish')
        alive['value'] = False
        raise error_type("publisher's context is invalid")

    controller = fake_controller(crash)
    module.RosRobotController.pub_callback(controller)

    assert calls == ['publish']
    assert controller.running and not controller.publisher_stop.is_set(), (
        'the context race must be handled even before stop_publishers() starts cleanup')


@pytest.mark.parametrize('error_type', [FakeRCLError, FakeInvalidHandle])
def test_rrc_publish_errors_are_not_suppressed_while_context_is_live(rrc_module, error_type):
    module, alive = rrc_module
    alive['value'] = True

    def crash(_publisher):
        raise error_type('runtime publisher failure')

    with pytest.raises(error_type, match='runtime publisher failure'):
        module.RosRobotController.pub_callback(fake_controller(crash))
