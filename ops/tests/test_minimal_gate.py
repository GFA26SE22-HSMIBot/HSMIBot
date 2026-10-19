"""SB-02A source-backed MINIMAL assessment, without runtime/module activation."""

import ast
from pathlib import Path
from types import MethodType, SimpleNamespace
import unittest
from unittest import mock

from robot_ops import bringup
from test_demo_motion_safety import definitions
from test_gateway_deployment import load_launcher


ROOT = Path(__file__).resolve().parents[2]
AGENT = ROOT / 'ros2_ws/src/robot_agent/robot_agent'


def method(path, owner, name):
    tree = ast.parse(path.read_text())
    cls = next(node for node in tree.body if isinstance(node, ast.ClassDef) and node.name == owner)
    return next(node for node in cls.body if isinstance(node, ast.FunctionDef) and node.name == name)


def calls(node):
    return {ast.unparse(child.func) for child in ast.walk(node) if isinstance(child, ast.Call)}


class MinimalGateTests(unittest.TestCase):
    def test_minimal_uses_its_own_isolation_gate_not_full_motion_approval(self):
        report = bringup.inspect('up', 'minimal')
        gates = {row['name']: row for row in report['gates']}
        for name in bringup.FULL_DEMO_GATES:
            self.assertFalse(gates[name]['required_for_profile'])
            self.assertEqual(gates[name]['scope'], 'full_demo')
            self.assertNotIn(gates[name]['code'], report['blockers'])
        self.assertTrue(gates['minimal_isolation']['required_for_profile'])
        self.assertIn(gates['minimal_isolation']['code'], report['blockers'])
        self.assertEqual(report['overall_status'], 'BLOCKED')
        self.assertFalse(report['minimal_ready'])
        self.assertFalse(report['control_authorized'])

    def test_full_motion_gates_remain_required_and_isolation_is_not_inferred(self):
        report = bringup.inspect('up', 'full')
        gates = {row['name']: row for row in report['gates']}
        for name in bringup.FULL_DEMO_GATES:
            self.assertTrue(gates[name]['required_for_profile'])
        self.assertFalse(gates['minimal_isolation']['required_for_profile'])
        self.assertIn('BACKEND_ONLY_NEW_MOTION_AUTHORITY_UNVERIFIED', report['blockers'])
        self.assertFalse(report['full_ready'])

    def test_launch_mode_and_freshness_remain_required_for_both_profiles(self):
        for profile in ('full', 'minimal'):
            gates = {row['name']: row for row in bringup.inspect('up', profile)['gates']}
            self.assertTrue(gates['gateway_backend_mode']['required_for_profile'])
            self.assertEqual(gates['gateway_backend_mode']['status'], 'BLOCKED')
            self.assertTrue(gates['command_freshness']['required_for_profile'])

    def test_agent_constructor_calls_adapters_but_no_physical_driver_or_publish(self):
        constructor = method(AGENT / 'agent_node.py', 'RobotAgentNode', '__init__')
        invoked = calls(constructor)
        self.assertTrue({'Nav2NavigationAdapter', 'SerialEnvironmentAdapter',
                         'RosCameraAdapter', 'WonderEchoI2C'} <= invoked)
        self.assertFalse(any(name in invoked for name in ('Board', 'SMBus', 'serial.Serial')))
        self.assertFalse(any(name.endswith(('.publish', '.send_goal_async', '.set_motor_speed',
                                             '.pwm_servo_set_offset', '.read_sample', '.speak'))
                             for name in invoked))
        # This is a constructor trace, not proof that the full Agent is WAIT-only.
        self.assertIn('NavigateStep', invoked)
        self.assertIn('ExecuteActionStep', invoked)
        self.assertIn('self._initialize_request_pipeline', invoked)
        shared = calls(method(AGENT / 'request_pipeline.py', 'AgentRequestPipeline', '_initialize_request_pipeline'))
        self.assertIn('self.create_subscription', shared)

    def test_serial_and_i2c_constructors_do_not_open_devices(self):
        serial = calls(method(AGENT / 'adapters/serial_environment.py', 'SerialEnvironmentAdapter', '__init__'))
        i2c = calls(method(AGENT / 'adapters/wonderecho_i2c.py', 'WonderEchoI2C', '__init__'))
        self.assertEqual(serial, set())
        self.assertEqual(i2c, {'threading.Lock'})

    def test_nav2_constructor_creates_client_executor_without_goal_or_server_launch(self):
        invoked = calls(method(AGENT / 'adapters/nav2_navigation.py', 'Nav2NavigationAdapter', '__init__'))
        self.assertTrue({'ActionClient', 'MultiThreadedExecutor', 'threading.Thread',
                         'self._spin_thread.start'} <= invoked)
        self.assertFalse(any(name.endswith(('.publish', '.send_goal_async', '.run', '.Popen')) for name in invoked))

    def test_camera_and_audio_constructors_are_lazy(self):
        camera = calls(method(AGENT / 'adapters/ros_camera.py', 'RosCameraAdapter', '__init__'))
        self.assertIn('node.create_subscription', camera)
        self.assertNotIn('cv2.VideoCapture', camera)
        self.assertNotIn('MjpegStreamServer', camera)
        for path, owner in (('adapters/espeak_dynamic_tts.py', 'EspeakDynamicTTSAdapter'),
                            ('adapters/wonderecho_preset_audio.py', 'WonderEchoPresetAudioAdapter'),
                            ('adapters/voice_command.py', 'WonderEchoVoiceAdapter')):
            invoked = calls(method(AGENT / path, owner, '__init__'))
            self.assertFalse(any(name.endswith(('.speak', '.run', '.read_command_id', '.request_playback')) for name in invoked))

    def condition(self):
        success = mock.Mock(side_effect=lambda step, output: dict(step_id=step, output=output))
        scope = definitions(AGENT / 'steps/condition.py', ('execute', '_wait'),
                            dict(StepResult=SimpleNamespace(success=success)), owner='ConditionStep')
        handler = SimpleNamespace(_sleep=mock.Mock(), REASONS={'USER_INSPECTION', 'DELAY', 'CAMERA_STABILIZATION'})
        handler._wait = MethodType(scope['_wait'], handler)
        return scope['execute'], handler, success

    def test_wait_one_second_uses_only_injected_sleep_and_returns_expected_payload(self):
        execute, handler, success = self.condition()
        request = SimpleNamespace(action='WAIT', step_id='wait-1',
                                  params=dict(duration_seconds=1, reason='USER_INSPECTION'))
        output = execute(handler, request, object())
        handler._sleep.assert_called_once_with(1)
        self.assertEqual(output, dict(step_id='wait-1', output=dict(
            action='WAIT', duration_seconds=1, reason='USER_INSPECTION')))
        success.assert_called_once()

    def test_existing_wait_has_no_upper_bound_so_trial_admission_must_cap_duration(self):
        _, handler, _ = self.condition()
        handler._wait(SimpleNamespace(step_id='wait-long', params=dict(duration_seconds=1000000)))
        handler._sleep.assert_called_once_with(1000000)  # Mock only: no actual sleep.

    def test_gateway_launcher_rejects_realtime_or_commands_before_runtime_config_import(self):
        launcher = load_launcher()
        mapping = dict(state_dir='/trial/state', media_root='/trial/media', producer_media_root='/trial/media',
                       **{flag: False for flag in launcher.FLAGS})
        for flag in ('realtime_enabled', 'commands_enabled'):
            selected = dict(mapping, **{flag: True})
            reader = mock.Mock()
            reader.read.return_value = b'fixture'
            with mock.patch.object(launcher, 'canonical', return_value='/trial/config.yaml'), \
                    mock.patch.object(launcher, 'ReadOnlySystem', return_value=reader), \
                    mock.patch.object(launcher, '_gateway_mapping', return_value=selected):
                with self.assertRaises(launcher.Rejected):
                    launcher.validate_config('/trial/config.yaml')

    def test_gateway_launcher_rejects_backend_endpoint_even_with_all_flags_disabled(self):
        launcher = load_launcher()
        mapping = dict(state_dir='/trial/state', media_root='/trial/media', producer_media_root='/trial/media',
                       realtime_url='wss://staging.invalid/robot', **{flag: False for flag in launcher.FLAGS})
        with mock.patch.object(launcher, 'canonical', return_value='/trial/config.yaml'), \
                mock.patch.object(launcher, 'ReadOnlySystem') as reader, \
                mock.patch.object(launcher, '_gateway_mapping', return_value=mapping):
            reader.return_value.read.return_value = b'fixture'
            with self.assertRaises(launcher.Rejected):
                launcher.validate_config('/trial/config.yaml')

    def test_store_is_constructed_before_worker_lock_and_flags_do_not_skip_it(self):
        constructor = method(ROOT / 'ros2_ws/src/robot_gateway/robot_gateway/node.py', 'GatewayNode', '__init__')
        invocations = [node for node in ast.walk(constructor) if isinstance(node, ast.Call)]
        store_line = next(node.lineno for node in invocations if ast.unparse(node.func) == 'Store')
        worker_line = next(node.lineno for node in invocations if ast.unparse(node.func) == 'self.worker.start')
        self.assertLess(store_line, worker_line)
        top_level = [ast.unparse(node) for node in constructor.body if isinstance(node, ast.Assign)]
        self.assertIn('self.store = Store(config)', top_level)


if __name__ == '__main__':
    unittest.main()
