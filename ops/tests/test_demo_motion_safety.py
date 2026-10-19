"""Offline excerpts of existing guards; no runtime imports, ROS, DB or hardware.

Only named definitions are compiled from audited source, with fake collaborators.
These tests exercise decision logic, not physical stop or full transport E2E.
"""

import ast
from concurrent.futures import Future
from contextlib import nullcontext
from datetime import datetime, timezone
import json
from pathlib import Path
import threading
from types import MethodType, SimpleNamespace
import unittest
from unittest import mock

from robot_ops import bringup


ROOT = Path(__file__).resolve().parents[2]
GATEWAY = ROOT / 'ros2_ws/src/robot_gateway/robot_gateway'
AGENT = ROOT / 'ros2_ws/src/robot_agent/robot_agent'


def definitions(path, names, namespace=None, owner=None):
    """Exclude every import, constructor, module initializer and main function."""
    tree = ast.parse(path.read_text())
    body = tree.body
    if owner:
        body = next(node.body for node in body if isinstance(node, ast.ClassDef) and node.name == owner)
    selected = [node for node in body if isinstance(node, (ast.FunctionDef, ast.ClassDef)) and node.name in names]
    if {node.name for node in selected} != set(names):
        raise AssertionError('Audited definitions changed')
    program = ast.Module(body=[ast.ImportFrom(module='__future__', names=[ast.alias(name='annotations')], level=0), *selected], type_ignores=[])
    scope = dict(namespace or {})
    exec(compile(ast.fix_missing_locations(program), str(path), 'exec'), scope)
    return scope


class DemoMotionSafetyTests(unittest.TestCase):
    def setUp(self):
        # Read the actual literal allowlist without evaluating module initializers.
        protocol_tree = ast.parse((GATEWAY / 'realtime_protocol.py').read_text())
        allowlist = ast.literal_eval(next(node.value for node in protocol_tree.body
            if isinstance(node, ast.Assign) and any(isinstance(target, ast.Name)
                and target.id == 'ALLOWLIST' for target in node.targets)))
        scope = definitions(GATEWAY / 'realtime_protocol.py',
                            ('ProtocolError', 'epoch', 'command_error'),
                            dict(datetime=datetime, timezone=timezone, ALLOWLIST=allowlist))
        self.command_error = scope['command_error']
        self.config = SimpleNamespace(commands_enabled=True, realtime_command_ttl=30.0,
                                      realtime_clock_skew=30.0)
        self.permits = definitions(GATEWAY / 'realtime_session.py', ('permits',), owner='RealtimeSession')['permits']
        self.session = SimpleNamespace(gate=threading.RLock(), ready=True, allow_steps=True,
                                       fault=threading.Event(), config=self.config,
                                       session_id='current', clock=lambda: 1000.0)
        self.session.permits = MethodType(self.permits, self.session)

    @staticmethod
    def command(sent=995, expiry=1010, kind='step.dispatch'):
        stamp = lambda seconds: datetime.fromtimestamp(seconds, timezone.utc).isoformat()
        return dict(type=kind, timestamp=stamp(sent), expires_at=stamp(expiry),
                    payload=dict(type='NAVIGATE', action='MOVE_TO_POINT'))

    def test_expiry_rejected_at_deadline_for_dispatch_and_cancel(self):
        for kind in ('step.dispatch', 'step.cancel'):
            for expiry in (999, 1000):
                self.assertEqual(self.command_error(self.command(expiry=expiry, kind=kind), self.config, 1000), 'COMMAND_EXPIRED')

    def test_excess_ttl_future_clock_and_old_timestamp_rejected(self):
        for sent, expiry in ((995, 1030), (1040, 1050), (900, 1010)):
            self.assertEqual(self.command_error(self.command(sent, expiry), self.config, 1000), 'INVALID_COMMAND_DEADLINE')

    def test_disabled_commands_rejected_and_valid_deadline_does_not_prove_authority(self):
        self.assertIsNone(self.command_error(self.command(), self.config, 1000))
        self.config.commands_enabled = False
        self.assertEqual(self.command_error(self.command(), self.config, 1000), 'COMMANDS_DISABLED')
        # A valid protocol deadline cannot satisfy deployment/physical authority.
        report = bringup.inspect('up')
        self.assertFalse(report['control_authorized'])
        self.assertIn('BACKEND_ONLY_NEW_MOTION_AUTHORITY_UNVERIFIED', report['blockers'])

    def test_stale_session_fault_and_disconnection_disarm_publication(self):
        self.assertFalse(self.session.permits('step.dispatch', 'old-session'))
        self.session.fault.set()
        self.assertFalse(self.session.permits('step.dispatch', 'current'))
        self.session.fault.clear()
        self.session.ready = self.session.allow_steps = False
        for kind in ('step.dispatch', 'step.cancel'):
            self.assertFalse(self.session.permits(kind, 'current'))

    def test_deny_new_steps_can_still_allow_valid_cancellation(self):
        self.session.allow_steps = False
        self.assertFalse(self.session.permits('step.dispatch', 'current'))
        self.assertTrue(self.session.permits('step.cancel', 'current'))

    def publication(self, deadline=1010, session='current'):
        future = Future()
        future.set_result(dict(kind='step.dispatch', session=session, deadline=deadline,
                               body=dict(workflow_id='run', step_id='step')))
        bridge = SimpleNamespace(next_zone_write=float('inf'), pending=('command', future),
                                 session=self.session, journal=mock.Mock(), store=mock.Mock(),
                                 step_publisher=mock.Mock(), cancel_publisher=mock.Mock(),
                                 fault=threading.Event(), node=mock.Mock())
        tick = definitions(GATEWAY / 'ros_bridge.py', ('tick',), owner='RealtimeBridge',
                           namespace=dict(time=SimpleNamespace(monotonic=lambda: 0),
                                          canonical=json.dumps, String=SimpleNamespace))['tick']
        return tick, bridge

    def test_expiry_while_queued_is_rechecked_before_ros_publish(self):
        tick, bridge = self.publication(deadline=1000)
        tick(bridge)
        bridge.step_publisher.publish.assert_not_called()
        bridge.journal.submit.assert_called_once_with(bridge.store.not_published, 'command', 'SESSION_DISARMED')

    def test_session_loss_while_queued_prevents_ros_publish(self):
        for stale_session in (True, False):
            tick, bridge = self.publication(session='old' if stale_session else 'current')
            self.session.ready = stale_session
            tick(bridge)
            bridge.step_publisher.publish.assert_not_called()
            bridge.cancel_publisher.publish.assert_not_called()

    def test_valid_queued_command_uses_only_fake_publisher(self):
        tick, bridge = self.publication()
        tick(bridge)
        bridge.step_publisher.publish.assert_called_once()
        bridge.journal.submit.assert_called_once_with(bridge.store.published, 'command')

    def test_disconnect_marks_uncertainty_without_replay_or_motion_cancellation(self):
        rows = [dict(id='a', state='RECEIVED', session='current'),
                dict(id='b', state='PUBLISH_INTENT', session='current'),
                dict(id='c', state='PUBLISHED', session='current'),
                dict(id='d', state='PUBLISHED', session='other')]
        store = SimpleNamespace(write=nullcontext, db=mock.Mock(), _transition=mock.Mock())
        store.db.execute.return_value.fetchall.return_value = rows
        disconnect = definitions(GATEWAY / 'realtime_store.py', ('disconnect',), owner='RealtimeStore')['disconnect']
        disconnect(store, 'current')
        self.assertEqual(store._transition.call_args_list, [
            mock.call('a', 'NOT_PUBLISHED', 'CONNECTION_OR_PROCESS_INTERRUPTED'),
            mock.call('b', 'DELIVERY_UNCERTAIN', 'CONNECTION_OR_PROCESS_INTERRUPTED'),
            mock.call('c', 'DELIVERY_UNCERTAIN', 'CONNECTION_OR_PROCESS_INTERRUPTED')])
        # Fake collaborator exposes no ROS publisher or cancellation mechanism.
        # Preserving uncertainty cannot be claimed to stop the physical robot.

    def agent_cancel(self, active_type='NAVIGATE', workflow='run', step='step'):
        agent = SimpleNamespace(_state_lock=threading.Lock(), _active_workflow_id='run',
                                _active_step_id='step', _active_step_type=active_type,
                                _active_communicate_input_type='TEXT', _navigation=mock.Mock(),
                                _publish_cancel_result=mock.Mock(), get_logger=mock.Mock())
        callback = definitions(AGENT / 'request_pipeline.py', ('_cancel_callback',),
                               dict(json=json), owner='AgentRequestPipeline')['_cancel_callback']
        callback(agent, SimpleNamespace(data=json.dumps(dict(workflow_id=workflow, step_id=step))))
        return agent

    def test_cancellation_must_match_active_workflow_and_step(self):
        for workflow, step in (('other', 'step'), ('run', 'other')):
            agent = self.agent_cancel(workflow=workflow, step=step)
            agent._navigation.cancel_current_goal.assert_not_called()
            self.assertFalse(agent._publish_cancel_result.call_args.kwargs['success'])

    def test_wait_cancellation_is_unsupported(self):
        agent = self.agent_cancel(active_type='CONDITION')
        agent._navigation.cancel_current_goal.assert_not_called()
        self.assertFalse(agent._publish_cancel_result.call_args.kwargs['success'])

    def test_navigation_cancel_ack_does_not_clear_active_execution(self):
        agent = self.agent_cancel()
        agent._navigation.cancel_current_goal.assert_called_once_with()
        self.assertEqual(agent._active_step_id, 'step')
        self.assertEqual(agent._active_workflow_id, 'run')

    def test_nav2_cancel_timeout_rejection_and_ack_semantics(self):
        cancel = definitions(AGENT / 'adapters/nav2_navigation.py', ('cancel_current_goal',),
                             dict(NavigationResult=SimpleNamespace), owner='Nav2NavigationAdapter')['cancel_current_goal']
        for wait, goals, expected in ((False, [], False), (True, [], False), (True, [object()], True)):
            handle = mock.Mock()
            handle.cancel_goal_async.return_value.result.return_value.goals_canceling = goals
            adapter = SimpleNamespace(_goal_lock=threading.Lock(), _current_goal_handle=handle,
                                      _action_name='/navigate_to_pose', _wait_future=mock.Mock(return_value=wait))
            result = cancel(adapter)
            self.assertEqual(result.success, expected)
            self.assertIs(adapter._current_goal_handle, handle)
            self.assertNotIn('cancel_confirmed', result.data)

    def test_both_profiles_require_authority_stop_freshness_cancel_and_loss_acceptance(self):
        for profile in ('full', 'minimal'):
            report = bringup.inspect('up', profile)
            gates = {gate['name']: gate for gate in report['gates']}
            self.assertEqual(gates['motion_authority']['status'], 'BLOCKED')
            self.assertEqual(gates['connectivity_loss']['status'], 'BLOCKED')
            for name in ('emergency_stop', 'command_freshness', 'cancellation'):
                self.assertEqual(gates[name]['status'], 'UNVERIFIED')
            self.assertFalse(report['full_ready'])
            self.assertFalse(report['minimal_ready'])
            self.assertEqual(report['actions'], [])


if __name__ == '__main__':
    unittest.main()
