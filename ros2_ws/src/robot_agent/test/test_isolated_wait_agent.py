"""Actual Agent code with fake ROS/executor; no runtime, device or network I/O."""

import ast
import builtins
from contextlib import contextmanager
import importlib
import json
from pathlib import Path
import sys
from types import ModuleType, SimpleNamespace
import unittest
from unittest import mock



ROOT = Path(__file__).resolve().parents[4]


class ManualExecutor:
    def __init__(self, **kwargs):
        self.pending = []

    def submit(self, fn, *args):
        self.pending.append((fn, args))

    def run_next(self):
        fn, args = self.pending.pop(0)
        return fn(*args)

    def shutdown(self, **kwargs):
        self.pending.clear()


class FakeNode:
    def __init__(self, name):
        self.name = name
        self.publications = {}
        self.subscriptions = {}
        self.timers = []
        self.logger = mock.Mock()

    def create_publisher(self, kind, topic, depth):
        messages = []
        self.publications[topic] = messages
        return SimpleNamespace(publish=lambda message: messages.append(json.loads(message.data)))

    def create_subscription(self, kind, topic, callback, depth):
        self.subscriptions[topic] = callback
        return object()

    def create_timer(self, interval, callback):
        self.timers.append((interval, callback))
        return object()

    def get_logger(self):
        return self.logger

    def destroy_node(self):
        pass


def module(name, **attrs):
    result = ModuleType(name)
    result.__dict__.update(attrs)
    return result


@contextmanager
def fake_ros_agent(standard=False):
    """Load trusted source while refusing all real ROS/hardware imports."""
    ros = module('rclpy', init=mock.Mock(), spin=mock.Mock(),
                 spin_once=mock.Mock(side_effect=KeyboardInterrupt), ok=lambda: True, shutdown=mock.Mock())
    fakes = {'rclpy': ros, 'rclpy.node': module('rclpy.node', Node=FakeNode),
             'std_msgs': module('std_msgs'), 'std_msgs.msg': module('std_msgs.msg', String=SimpleNamespace)}
    with mock.patch.dict(sys.modules), mock.patch.object(sys, 'path', sys.path[:]):
        for name in list(sys.modules):
            if name == 'robot_agent' or name.startswith('robot_agent.'):
                del sys.modules[name]
        sys.path.insert(0, str(ROOT / 'ros2_ws/src/robot_agent'))
        sys.modules.update(fakes)
        if standard:
            from robot_agent.steps.base import BaseStep
            from robot_agent.models import StepResult

            def fake_step(kind):
                class Step(BaseStep):
                    def __init__(self, *args, **kwargs):
                        pass

                    @property
                    def step_type(self):
                        return kind

                    def execute(self, request, context):
                        return StepResult.success(request.step_id, {'fake_adapter': kind})
                return Step

            adapters = {
                'nav2_navigation': 'Nav2NavigationAdapter',
                'ros_camera': 'RosCameraAdapter', 'vision_result': 'VisionResultAdapter',
                'face_recognition_result': 'FaceRecognitionResultAdapter', 'motion_result': 'MotionResultAdapter',
                'text_command': 'TextCommandAdapter', 'voice_command': 'WonderEchoVoiceAdapter',
                'wonderecho_preset_audio': 'WonderEchoPresetAudioAdapter', 'espeak_dynamic_tts': 'EspeakDynamicTTSAdapter',
                'notification': 'UnconfiguredNotificationAdapter', 'wonderecho_i2c': 'WonderEchoI2C',
            }
            for suffix, name in adapters.items():
                sys.modules['robot_agent.adapters.' + suffix] = module(
                    'robot_agent.adapters.' + suffix, **{name: mock.Mock(return_value=mock.Mock())})
            sys.modules['robot_agent.environment_topic'] = module(
                'robot_agent.environment_topic', RosEnvironmentAdapter=mock.Mock(return_value=mock.Mock()))
            for suffix, name, kind in (
                    ('navigate', 'NavigateStep', 'NAVIGATE'), ('sense_and_detect', 'SenseAndDetectStep', 'SENSE_AND_DETECT'),
                    ('communicate', 'CommunicateStep', 'COMMUNICATE'), ('execute_action', 'ExecuteActionStep', 'EXECUTE_ACTION'),
                    ('notify', 'NotifyStep', 'NOTIFY')):
                sys.modules['robot_agent.steps.' + suffix] = module('robot_agent.steps.' + suffix, **{name: fake_step(kind)})
            sys.modules.update({
                'ament_index_python': module('ament_index_python'),
                'ament_index_python.packages': module('ament_index_python.packages', get_package_share_directory=lambda _: '/approved'),
                'rclpy.duration': module('rclpy.duration', Duration=mock.Mock()),
                'rclpy.time': module('rclpy.time', Time=mock.Mock()),
                'tf2_ros': module('tf2_ros', Buffer=mock.Mock(), TransformListener=mock.Mock(), TransformException=RuntimeError),
                'robot_agent.world_model': module('robot_agent.world_model', load_world_model=mock.Mock(), ZoneManager=mock.Mock()),
            })
        # Match Python's package/submodule relationship, including Python 3.10's
        # mock.patch dotted-name lookup. No real ROS module is imported.
        for name, child in list(sys.modules.items()):
            parent, separator, attribute = name.rpartition('.')
            if separator and parent in sys.modules and (
                    name.startswith(('rclpy.', 'std_msgs.', 'ament_index_python.'))):
                setattr(sys.modules[parent], attribute, child)
        original_import = builtins.__import__

        def guarded_import(name, *args, **kwargs):
            forbidden = ('cv2', 'cv_bridge', 'sensor_msgs', 'nav2_msgs', 'action_msgs', 'serial', 'smbus2',
                         'robot_agent.adapters', 'robot_agent.world_model', 'tf2_ros', 'ament_index_python',
                         'ros_robot_controller', 'hiwonder', 'RPi', 'Jetson', 'gpiod', 'smbus',
                         'onnxruntime', 'torch', 'tensorflow', 'rclpy.action')
            if not standard and any(name == prefix or name.startswith(prefix + '.') for prefix in forbidden):
                raise AssertionError('Optional hardware import: ' + name)
            return original_import(name, *args, **kwargs)

        with mock.patch('concurrent.futures.ThreadPoolExecutor', ManualExecutor), \
                mock.patch('builtins.__import__', side_effect=guarded_import):
            target = importlib.import_module('robot_agent.agent_node' if standard else 'robot_agent.wait_only_test_node')
            yield target, ros


def payload(**changes):
    value = dict(workflow_id='workflow-1', step_id='wait-1', type='CONDITION', action='WAIT',
                 params=dict(duration_seconds=1, reason='USER_INSPECTION'))
    value.update(changes)
    return value


class IsolatedWaitAgentTests(unittest.TestCase):
    def send(self, node, value):
        node._request_callback(SimpleNamespace(data=json.dumps(value)))

    def result(self, node):
        return node.publications['/robot_agent/step_result'][-1]

    def test_no_optional_imports_adapters_nav2_tf_or_hardware_construction(self):
        with fake_ros_agent() as (target, ros):
            node = target.WaitOnlyTestAgentNode()
            self.assertEqual(node.name, 'robot_agent_wait_only_test')
            self.assertEqual(set(node.subscriptions), {'/robot_agent/step_request', '/robot_agent/cancel_request'})
            self.assertEqual(set(node.publications), {'/robot_agent/step_result', '/robot_agent/cancel_result'})
            self.assertEqual(node.timers, [])
            for attribute in ('_navigation', '_camera', '_environment', '_wonderecho', '_tf_buffer'):
                self.assertFalse(hasattr(node, attribute))
            self.assertNotIn('robot_agent.agent_node', sys.modules)
            self.assertFalse(any(name.startswith('robot_agent.adapters.') for name in sys.modules))
            ros.init.assert_not_called()

    def test_one_second_wait_runs_real_dispatcher_and_preserves_result_contract(self):
        with fake_ros_agent() as (target, _):
            node = target.WaitOnlyTestAgentNode()
            handler = node._dispatcher._registry.get('CONDITION')
            handler._sleep = mock.Mock()
            self.send(node, payload())
            self.assertEqual(len(node._worker.pending), 1)
            self.assertEqual(node.publications['/robot_agent/step_result'], [])
            node._worker.run_next()
            handler._sleep.assert_called_once_with(1)
            self.assertEqual(self.result(node), dict(workflow_id='workflow-1', step_id='wait-1', status='SUCCEEDED',
                output=dict(action='WAIT', duration_seconds=1, reason='USER_INSPECTION'), error=None))
            self.assertIsNone(node._active_step_id)

    def test_oversized_missing_malformed_and_nonfinite_durations_are_failed_before_submit(self):
        with fake_ros_agent() as (target, _):
            node = target.WaitOnlyTestAgentNode()
            for value in (None, True, False, 0, -1, 2, 1000000, 1.0, 0.5, '1', [], {}, float('nan'), float('inf'), float('-inf')):
                self.send(node, payload(params={'duration_seconds': value}))
                self.assertEqual(self.result(node)['status'], 'FAILED')
                self.assertEqual(node._worker.pending, [])
            self.send(node, payload(params={}))
            self.assertEqual(self.result(node)['step_id'], 'wait-1')
            self.assertEqual(self.result(node)['workflow_id'], 'workflow-1')
            self.assertEqual(self.result(node)['status'], 'FAILED')

    def test_every_hardware_step_and_condition_check_if_rejected(self):
        with fake_ros_agent() as (target, _):
            node = target.WaitOnlyTestAgentNode()
            for kind, action in (('NAVIGATE', 'MOVE_TO_POINT'), ('NAVIGATE', 'PATROL_ZONE'), ('NAVIGATE', 'DOCK'),
                    ('EXECUTE_ACTION', 'CAPTURE_MEDIA'), ('EXECUTE_ACTION', 'PLAY_AUDIO'),
                    ('SENSE_AND_DETECT', 'READ_ENVIRONMENT'), ('SENSE_AND_DETECT', 'ANALYZE_VISION'),
                    ('COMMUNICATE', 'RECEIVE_COMMAND'), ('NOTIFY', 'LOG_EVENT'), ('MOTOR', 'FORWARD'),
                    ('AI', 'RECOGNIZE'), ('CONDITION', 'CHECK_IF'), ('condition', 'WAIT'), ('CONDITION', 'wait')):
                self.send(node, payload(type=kind, action=action))
                self.assertEqual(self.result(node)['status'], 'FAILED')
                self.assertEqual(self.result(node)['workflow_id'], 'workflow-1')
                self.assertEqual(self.result(node)['step_id'], 'wait-1')
                self.assertEqual(node._worker.pending, [])

    def test_every_gateway_allowlisted_operation_except_wait_is_rejected(self):
        tree = ast.parse((ROOT / 'ros2_ws/src/robot_gateway/robot_gateway/realtime_protocol.py').read_text())
        allowed = ast.literal_eval(next(node.value for node in tree.body if isinstance(node, ast.Assign)
            and any(isinstance(target, ast.Name) and target.id == 'ALLOWLIST' for target in node.targets)))
        with fake_ros_agent() as (target, _):
            node = target.WaitOnlyTestAgentNode()
            for kind, actions in allowed.items():
                for action in actions:
                    if (kind, action) != ('CONDITION', 'WAIT'):
                        self.send(node, payload(type=kind, action=action))
                        self.assertEqual(self.result(node)['status'], 'FAILED', (kind, action))
                        self.assertEqual(node._worker.pending, [])

    def test_unknown_payload_params_and_invalid_reason_rejected(self):
        with fake_ros_agent() as (target, _):
            node = target.WaitOnlyTestAgentNode()
            for value in (payload(motor=True), payload(params={'duration_seconds': 1, 'camera': True}),
                          payload(params={'duration_seconds': 1, 'reason': 'FORWARD'}),
                          payload(params={'duration_seconds': 1, 'reason': None})):
                self.send(node, value)
                self.assertEqual(self.result(node)['status'], 'FAILED')
                self.assertEqual(node._worker.pending, [])

    def test_existing_optional_reason_and_default_workflow_semantics_preserved(self):
        with fake_ros_agent() as (target, _):
            node = target.WaitOnlyTestAgentNode()
            node._dispatcher._registry.get('CONDITION')._sleep = mock.Mock()
            value = payload(params={'duration_seconds': 1})
            del value['workflow_id']
            self.send(node, value)
            node._worker.run_next()
            self.assertEqual(self.result(node)['workflow_id'], 'default')
            self.assertEqual(self.result(node)['output']['reason'], 'DELAY')

    def test_busy_and_duplicate_correlation_remain_real_pipeline_behavior(self):
        with fake_ros_agent() as (target, _):
            node = target.WaitOnlyTestAgentNode()
            node._dispatcher._registry.get('CONDITION')._sleep = mock.Mock()
            self.send(node, payload())
            self.send(node, payload(step_id='busy-step'))
            self.assertEqual(self.result(node)['step_id'], 'busy-step')
            self.assertIn('busy', self.result(node)['error'])
            node._worker.run_next()
            self.send(node, payload())
            self.assertIn('already completed', self.result(node)['error'])

    def test_cancellation_does_not_fabricate_wait_termination(self):
        with fake_ros_agent() as (target, _):
            node = target.WaitOnlyTestAgentNode()
            self.send(node, payload())
            for workflow, step in (('other', 'wait-1'), ('workflow-1', 'other'), ('workflow-1', 'wait-1')):
                node._cancel_callback(SimpleNamespace(data=json.dumps(dict(workflow_id=workflow, step_id=step))))
                result = node.publications['/robot_agent/cancel_result'][-1]
                self.assertFalse(result['success'])
                self.assertEqual(result['workflow_id'], workflow)
                self.assertEqual(result['step_id'], step)
            self.assertEqual(node._active_step_id, 'wait-1')

    def test_malformed_ambiguous_and_oversized_json_uses_existing_failed_error_contract(self):
        with fake_ros_agent() as (target, _):
            node = target.WaitOnlyTestAgentNode()
            for raw in ('{', '[]', '{"step_id":"a","step_id":"b"}', 'x' * 32769,
                        json.dumps(payload(workflow_id='')), json.dumps(payload(params=[]))):
                node._request_callback(SimpleNamespace(data=raw))
                result = self.result(node)
                self.assertEqual(result['status'], 'FAILED')
                self.assertIsNone(result['workflow_id'])
                self.assertIsNone(result['step_id'])
                self.assertEqual(node._worker.pending, [])

    def test_malformed_cancellation_retains_explicit_failure_contract(self):
        with fake_ros_agent() as (target, _):
            node = target.WaitOnlyTestAgentNode()
            for raw in ('{', '[]', '{}', '{"workflow_id":"run","step_id":null}'):
                node._cancel_callback(SimpleNamespace(data=raw))
                result = node.publications['/robot_agent/cancel_result'][-1]
                self.assertFalse(result['success'])
                self.assertIsNone(result['workflow_id'])
                self.assertIsNone(result['step_id'])

    def test_direct_dispatch_cannot_bypass_wait_guard_or_fake_success_on_sleep_failure(self):
        with fake_ros_agent() as (target, _):
            from robot_agent.models import StepRequest, WorkflowContext
            node = target.WaitOnlyTestAgentNode()
            handler = node._dispatcher._registry.get('CONDITION')
            handler._sleep = mock.Mock()
            for action, duration in (('CHECK_IF', 1), ('WAIT', 2)):
                result = node._dispatcher.dispatch(StepRequest('direct', 'CONDITION', action,
                    {'duration_seconds': duration}), WorkflowContext('run'))
                self.assertEqual(result.status.value, 'FAILED')
            handler._sleep.assert_not_called()
            handler._sleep.side_effect = RuntimeError('fake wait failed')
            self.send(node, payload())
            node._worker.run_next()
            self.assertEqual(self.result(node)['status'], 'FAILED')

    def test_normal_default_still_constructs_original_adapters_and_dispatch_rules(self):
        with fake_ros_agent(standard=True) as (target, ros):
            node = target.RobotAgentNode()
            self.assertEqual(node.name, 'robot_agent')
            self.assertEqual(set(node._dispatcher._registry.supported_step_types()),
                {'NAVIGATE', 'SENSE_AND_DETECT', 'CONDITION', 'COMMUNICATE', 'EXECUTE_ACTION', 'NOTIFY'})
            target.Nav2NavigationAdapter.assert_called_once_with()
            self.assertEqual(len(node.timers), 1)
            self.send(node, payload(type='NAVIGATE', action='MOVE_TO_POINT'))
            self.assertEqual(len(node._worker.pending), 1)
            node._worker.run_next()
            self.assertEqual(self.result(node)['status'], 'SUCCEEDED')  # Fake normal navigation handler.
            self.send(node, payload(step_id='normal-wait', params={'duration_seconds': 2}))
            node._dispatcher._registry.get('CONDITION')._sleep = mock.Mock()
            node._worker.run_next()
            self.assertEqual(self.result(node)['output']['duration_seconds'], 2)
            node.close()

    def test_standard_main_and_test_selection_are_distinct_without_real_ros(self):
        with fake_ros_agent() as (target, ros):
            target.main(args=['test-selection'])
            ros.init.assert_called_once_with(args=['test-selection'])
            ros.spin_once.assert_called_once()
            self.assertEqual(ros.spin_once.call_args.kwargs, {'timeout_sec': 0.1})
            ros.spin.assert_not_called()
            ros.shutdown.assert_called_once()
        with fake_ros_agent(standard=True) as (target, ros):
            target.main(args=None)
            self.assertIsInstance(ros.spin.call_args.args[0], target.RobotAgentNode)
            self.assertEqual(ros.spin.call_args.args[0].name, 'robot_agent')
        setup = (ROOT / 'ros2_ws/src/robot_agent/setup.py').read_text()
        self.assertIn('robot_agent_node = robot_agent.agent_node:main', setup)
        self.assertIn('robot_agent_wait_only_test_node = robot_agent.wait_only_test_node:main', setup)

    def test_idle_wait_is_bounded_and_sigterm_drains_and_destroys_node(self):
        import signal
        with fake_ros_agent() as (target, ros):
            previous = signal.getsignal(signal.SIGTERM)
            node = mock.Mock()
            ros.init.side_effect = lambda **_: signal.signal(signal.SIGTERM, signal.SIG_DFL)
            def idle_then_term(actual, timeout_sec):
                self.assertIs(actual, node)
                self.assertEqual(timeout_sec, 0.1)
                if ros.spin_once.call_count == 2:
                    signal.getsignal(signal.SIGTERM)(signal.SIGTERM, None)
            ros.spin_once.side_effect = idle_then_term
            with mock.patch.object(target, 'WaitOnlyTestAgentNode', return_value=node):
                target.main()
            self.assertEqual(ros.spin_once.call_count, 2)
            ros.spin.assert_not_called()
            node.close.assert_called_once_with()
            node.destroy_node.assert_called_once_with()
            ros.shutdown.assert_called_once_with()
            self.assertIs(signal.getsignal(signal.SIGTERM), previous)



if __name__ == '__main__':
    unittest.main()
