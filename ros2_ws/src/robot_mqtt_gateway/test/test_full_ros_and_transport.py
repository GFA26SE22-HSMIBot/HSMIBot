"""Real FULL facade, gate and transport with graph/ROS messages/network doubled."""

import json
import os
import queue
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from helpers import ROOT, topics
import sys
for relative in ('robot_agent', 'driver/controller', 'driver/ros_robot_controller'):
    sys.path.insert(0, str(ROOT / 'ros2_ws/src' / relative))

from controller.navigation_gate import NavigationGate
from controller.scan_safety import ScanSafety
from robot_mqtt_gateway.full_ros import FullRos
from robot_mqtt_gateway.full_transport import FullMqttTransport
from ros_robot_controller.motor_watchdog import MotorWatchdog, ZERO


class FullTransportTests(unittest.TestCase):
    def setUp(self):
        self.transport = FullMqttTransport.__new__(FullMqttTransport)
        self.transport.ready = self.transport.connected = True
        self.transport.epoch = 1
        self.transport.gate = threading.RLock()
        self.transport.events = queue.Queue(maxsize=128)
        self.transport.client = Mock()
        self.transport.topics = topics('hsmibot/v2')
        self.msg = SimpleNamespace(topic=self.transport.topics['COMMAND'],
            payload=b'{}', qos=1, retain=False, mid=1,
            properties=SimpleNamespace(MessageExpiryInterval=1))

    def test_missing_or_unbounded_mqtt_delivery_expiry_cannot_renew(self):
        for value in (None, 0, 2, 120, True):
            self.msg.properties.MessageExpiryInterval = value
            self.transport.on_message(self.transport.client, None, self.msg)
            self.assertIsNone(self.transport.pop())
        self.assertEqual(self.transport.client.ack.call_count, 5)

    def test_bounded_fresh_delivery_uses_existing_engine_event(self):
        self.transport.on_message(self.transport.client, None, self.msg)
        self.assertEqual(self.transport.pop(), (self.msg.topic, b'{}', 1, False, 1, 1))

    def test_stalled_local_queue_fences_transport(self):
        with patch('robot_mqtt_gateway.full_transport.time.monotonic', return_value=100):
            self.transport.on_message(self.transport.client, None, self.msg)
        with patch('robot_mqtt_gateway.full_transport.time.monotonic', return_value=100.251):
            self.assertIsNone(self.transport.pop())
        self.assertFalse(self.transport.ready)
        self.transport.client.disconnect.assert_called_once()

    def test_result_ack_does_not_need_new_wire_properties(self):
        self.msg.topic = self.transport.topics['RESULT_ACK']
        self.msg.properties = None
        self.transport.on_message(self.transport.client, None, self.msg)
        self.assertIsNotNone(self.transport.pop())


class ScanSafetyTests(unittest.TestCase):
    @staticmethod
    def scan(stamp=99.8, ranges=(0.5, float('inf'))):
        seconds = int(stamp)
        header = SimpleNamespace(frame_id='lidar_frame', stamp=SimpleNamespace(
            sec=seconds, nanosec=int(round((stamp - seconds) * 1e9))))
        return SimpleNamespace(header=header, range_min=0.15, range_max=12.0, ranges=ranges)

    def test_fresh_scan_window_matches_6_8_hz_fail_closed_budget(self):
        guard = ScanSafety()
        self.assertTrue(guard.observe(self.scan(), 10.0))
        self.assertTrue(guard.fresh(10.2, 100.0))
        self.assertFalse(guard.fresh(10.351, 100.0))
        self.assertGreater(guard.SOURCE_TIMEOUT, 2 / 6.8)
        self.assertLess(guard.SOURCE_TIMEOUT, 3 / 6.8)

    def test_stale_future_or_malformed_scan_cannot_retain_prior_evidence(self):
        guard = ScanSafety()
        guard.observe(self.scan(stamp=99.6), 10.0)
        self.assertFalse(guard.fresh(10.0, 100.0))
        guard.observe(self.scan(stamp=100.2), 10.0)
        self.assertFalse(guard.fresh(10.0, 100.0))
        guard.observe(self.scan(), 10.0)
        self.assertFalse(guard.observe(self.scan(ranges=(float('inf'), float('nan'))), 10.1))
        self.assertFalse(guard.fresh(10.1, 100.0))


class FullRosTests(unittest.TestCase):
    def setUp(self):
        self.node = Mock()
        self.nodes = [(name, '/') for name in ('robot_mqtt_gateway_full',
            'robot_agent_nav2_adapter', 'minimal_motor_bridge', 'ros_robot_controller',
            'velocity_smoother', 'collision_monitor', 'bt_navigator',
            'controller_server', 'behavior_server')]
        self.node.get_node_names_and_namespaces.side_effect = lambda: self.nodes
        def info(name):
            return SimpleNamespace(node_name=name, node_namespace='/')
        self.pubs = {topic: [info(name)] for topic, name in (
            ('/full/execution_lease', 'robot_mqtt_gateway_full'),
            ('/full/cmd_vel_smoothed', 'velocity_smoother'),
            ('/full/cmd_vel_safe', 'collision_monitor'),
            ('/full/set_motor', 'minimal_motor_bridge'),
            ('/full/motor_status', 'minimal_motor_bridge'),
            ('/full/navigate_to_pose/_action/status', 'bt_navigator'))}
        self.pubs['/full/cmd_vel_nav'] = [info('controller_server'), info('behavior_server')]
        self.subs = {topic: [info(name)] for topic, name in (
            ('/full/execution_lease', 'minimal_motor_bridge'),
            ('/full/cmd_vel_smoothed', 'collision_monitor'),
            ('/full/cmd_vel_safe', 'minimal_motor_bridge'),
            ('/full/set_motor', 'ros_robot_controller'),
            ('/full/cmd_vel_nav', 'velocity_smoother'))}
        self.node.get_publishers_info_by_topic.side_effect = lambda topic: self.pubs.get(topic, [])
        self.node.get_subscriptions_info_by_topic.side_effect = lambda topic: self.subs.get(topic, [])
        self.clients = {'robot_agent_nav2_adapter': [('/full/navigate_to_pose/_action/send_goal', [])]}
        self.node.get_client_names_and_types_by_node.side_effect = lambda name, ns: self.clients.get(name, [])
        self.adapter = Mock()
        self.localization = Mock()
        self.localization.ready.return_value = True
        self.ros = FullRos(self.node, SimpleNamespace, self.adapter, self.localization, configuration=SimpleNamespace(gate=threading.RLock(), syncing=False, world_model=object(), navigation_permitted=lambda _: True))
        self.status()

    def status(self):
        self.ros.status = dict(deadline=time.monotonic() + 0.3, execution=None,
                               faulted=False, graph_ready=True)

    def test_exact_owner_graph_admitted(self):
        self.assertTrue(self.ros.ready())

    def test_navigation_readiness_needs_no_sync_now_store(self):
        self.ros.configuration.world_model = None  # Backend resolved the goal; nothing was synchronized
        self.assertTrue(self.ros.ready())
        self.ros.configuration.syncing = True
        self.assertFalse(self.ros.ready())

    def test_unverified_localization_blocks_goal_and_motor_lease_with_valid_graph(self):
        self.localization.ready.return_value = False
        self.assertTrue(self.ros.graph_ready())
        self.assertFalse(self.ros.ready())
        request = dict(workflow_id='mission', step_id='step', type='NAVIGATE', action='MOVE_TO_POINT', params={})
        with self.assertRaisesRegex(RuntimeError, 'FULL_ADMISSION_FAILED'):
            self.ros.dispatch(request)
        self.adapter.move_to_point.assert_not_called()
        self.ros.lease.publish.assert_not_called()
        self.ros.active = request
        self.ros.renew('step', 2)
        self.assertEqual(json.loads(self.ros.lease.publish.call_args.args[0].data), {})
        self.adapter.move_to_point.assert_not_called()

    def test_truthy_nonboolean_localization_cannot_authorize_motion(self):
        self.localization.ready.return_value = Mock()
        self.assertFalse(self.ros.ready())

    def test_actual_localization_decision_blocks_missing_invalid_and_unconfirmed_start(self):
        from robot_mqtt_gateway.localization import LocalizationState
        decision = LocalizationState()
        self.ros.localization = decision
        for config in ('START_POSE_UNCONFIGURED', 'START_POSE_INVALID', 'START_POSE_CONFIGURED'):
            self.status()
            decision.update(config, 'test-map-session', True, True)
            self.assertTrue(self.ros.graph_ready())
            with self.subTest(config=config), self.assertRaisesRegex(RuntimeError, 'FULL_ADMISSION_FAILED'):
                self.ros.dispatch(dict(workflow_id='mission', step_id='step', type='NAVIGATE', params={}))
        self.adapter.move_to_point.assert_not_called()
        self.ros.lease.publish.assert_not_called()

    def test_localization_close_failure_still_closes_navigation_owner(self):
        self.localization.close.side_effect = RuntimeError('listener teardown')
        self.ros.execution = Mock()
        with self.assertRaisesRegex(RuntimeError, 'listener teardown'):
            self.ros.close()
        self.ros.execution.close.assert_called_once()

    def test_duplicate_gateway_or_legacy_agent_blocks(self):
        self.nodes.append(('robot_mqtt_gateway_full', '/'))
        self.assertFalse(self.ros.ready())
        self.nodes.pop()
        self.nodes.append(('robot_agent_wait_only_test', '/'))
        self.assertFalse(self.ros.ready())

    def test_unrelated_velocity_or_motor_writer_blocks(self):
        for topic in ('/full/cmd_vel_smoothed', '/full/cmd_vel_safe',
                      '/full/set_motor', '/full/cmd_vel_nav'):
            self.pubs[topic].append(SimpleNamespace(node_name='terminal', node_namespace='/'))
            self.assertFalse(self.ros.ready())
            self.pubs[topic].pop()

    def test_no_velocity_bypass_subscriber_is_allowed(self):
        info = SimpleNamespace(node_name='bypass', node_namespace='/')
        for topic in ('/full/cmd_vel_smoothed', '/full/cmd_vel_safe'):
            self.subs[topic].append(info)
            with self.subTest(topic=topic):
                self.assertFalse(self.ros.graph_ready())
            self.subs[topic].pop()

    def test_monitor_loss_duplicate_or_restart_without_output_blocks(self):
        self.nodes.remove(('collision_monitor', '/'))
        self.assertFalse(self.ros.graph_ready())
        self.nodes.append(('collision_monitor', '/'))
        self.nodes.append(('collision_monitor', '/'))
        self.assertFalse(self.ros.graph_ready())
        self.nodes.pop()
        self.pubs['/full/cmd_vel_safe'].clear()
        self.assertFalse(self.ros.graph_ready())

    def test_execution_fault_blocks_admission_but_not_graph_observation(self):
        self.ros.execution.faulted = True
        self.assertFalse(self.ros.ready())
        self.assertTrue(self.ros.graph_ready())

    def test_humble_behavior_plugins_each_publish_without_blocking(self):
        info = lambda name: SimpleNamespace(node_name=name, node_namespace='/')
        self.pubs['/full/cmd_vel_nav'] = [info('controller_server')] + [info('behavior_server')] * 5
        self.assertTrue(self.ros.ready())
        self.pubs['/full/cmd_vel_nav'].append(info('teleop'))
        self.assertFalse(self.ros.ready())

    def test_bt_navigator_relay_allowed_only_while_goal_pose_is_unfed(self):
        self.clients['bt_navigator'] = [('/full/navigate_to_pose/_action/send_goal', []),
                                        ('/full/disabled_navigate_through_poses/_action/send_goal', [])]
        self.assertTrue(self.ros.ready())
        self.pubs['/full/disabled_goal_pose'] = [SimpleNamespace(node_name='rviz', node_namespace='/')]
        self.assertFalse(self.ros.ready())

    def test_rviz_client_on_full_action_blocks(self):
        self.nodes.append(('rviz2', '/'))
        self.clients['rviz2'] = [('/full/navigate_to_pose/_action/send_goal', [])]
        self.assertFalse(self.ros.ready())

    def test_stale_bridge_status_or_watchdog_fault_blocks(self):
        self.ros.status['deadline'] = 0
        self.assertFalse(self.ros.ready())
        self.status()
        self.ros.status['faulted'] = True
        self.assertFalse(self.ros.ready())

    def test_unknown_execution_mode_keeps_the_real_graph(self):
        with patch.dict(os.environ, {'HSMIBOT_EXECUTION_MODE': 'true'}):
            self.assertTrue(self.ros.graph_ready())

    def test_simulation_mode_rejects_the_real_motor_graph(self):
        with patch.dict(os.environ, {'HSMIBOT_EXECUTION_MODE': 'simulation'}):
            self.assertFalse(self.ros.graph_ready())

    def test_simulation_graph_requires_sim_motor_nodes(self):
        self.nodes = [(name, '/') for name in (
            'robot_mqtt_gateway_full', 'robot_agent_nav2_adapter', 'sim_motor_bridge', 'sim_rrc',
            'velocity_smoother', 'collision_monitor', 'bt_navigator',
            'controller_server', 'behavior_server')]
        info = lambda name: SimpleNamespace(node_name=name, node_namespace='/')
        self.subs['/full/cmd_vel_safe'] = [info('sim_motor_bridge')]
        self.pubs['/full/set_motor'] = [info('sim_motor_bridge')]
        self.pubs['/full/motor_status'] = [info('sim_motor_bridge')]
        self.subs['/full/execution_lease'] = [info('sim_motor_bridge')]
        self.subs['/full/set_motor'] = [info('sim_rrc')]
        with patch.dict(os.environ, {'HSMIBOT_EXECUTION_MODE': 'simulation'}):
            self.assertTrue(self.ros.graph_ready())
            self.nodes.append(('ros_robot_controller', '/'))
            self.assertFalse(self.ros.graph_ready())

    def test_pending_nav2_acceptance_grants_no_motor_lease(self):
        self.ros.active = dict(step_id='step', params={})
        self.ros.admitted_model = self.ros.configuration.world_model
        self.adapter.has_active_goal.return_value = False
        self.ros.renew('step', 2)
        self.ros.lease.publish.assert_not_called()

    def test_configuration_cannot_bypass_localization_or_swap_during_navigation(self):
        request = dict(workflow_id='mission', step_id='step', type='NAVIGATE', params={})
        self.ros.configuration.navigation_permitted = lambda _: False
        with self.assertRaisesRegex(RuntimeError, 'FULL_ADMISSION_FAILED'):
            self.ros.dispatch(request)
        self.adapter.move_to_point.assert_not_called()
        self.ros.configuration.navigation_permitted = lambda _: True
        self.ros.dispatch(request)
        admitted = self.ros.configuration.world_model
        self.assertIs(self.ros.admitted_model, admitted)
        self.ros.configuration.navigation_permitted = Mock(side_effect=AssertionError('lease loop must not rehash map'))
        self.ros.configuration.world_model = object()
        self.ros.renew('step', 2)
        self.assertEqual(json.loads(self.ros.lease.publish.call_args.args[0].data), {})

    def test_cancel_reaches_actual_gate_and_driver_zero_before_action_cancel(self):
        writes = []
        driver = MotorWatchdog(writes.append)
        # Exercise the existing chassis conversion using only message-class doubles.
        import importlib
        modules = {'ros_robot_controller_msgs': SimpleNamespace(),
                   'ros_robot_controller_msgs.msg': SimpleNamespace(MotorState=SimpleNamespace,
                                                                    MotorsState=SimpleNamespace)}
        with patch.dict(sys.modules, modules):
            sys.modules.pop('controller.mecanum', None)
            chassis = importlib.import_module('controller.mecanum').MecanumChassis()
        def motor_command(x, y, z):
            msg = chassis.set_velocity(x, y, z)
            driver.command([[state.id, state.rps] for state in msg.data])
        gate = NavigationGate(motor_command)
        self.ros.lease.publish.side_effect = lambda msg: gate.lease(json.loads(msg.data))
        entered, release = threading.Event(), threading.Event()
        def move(**params):
            entered.set()
            release.wait(1)
            return SimpleNamespace(success=False)
        cancelled, cancel_writes = threading.Event(), []
        def cancel(**params):
            cancel_writes.append(writes[-1])
            cancelled.set()
        self.adapter.move_to_point.side_effect = move
        self.adapter.cancel_current_goal.side_effect = cancel
        self.ros.dispatch(dict(workflow_id='owned', step_id='step', type='NAVIGATE', action='MOVE_TO_POINT', params={}))
        self.assertTrue(entered.wait(1))
        self.ros.renew('step', 2)
        gate.velocity(0.2, 0.0, 0.5)
        self.assertNotEqual(writes[-1], ZERO)
        self.ros.stop('step', fault=True)
        self.assertEqual(writes[-1], ZERO)
        self.assertTrue(cancelled.wait(1))
        self.assertEqual(cancel_writes, [ZERO])
        gate.velocity(0.2, 0, 0)
        self.assertEqual(writes[-1], ZERO)
        release.set()
        self.ros.execution.thread.join(1)
        self.assertTrue(self.ros.faulted)
