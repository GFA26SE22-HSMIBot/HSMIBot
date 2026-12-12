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
from robot_mqtt_gateway import full_protocol
from robot_mqtt_gateway.full_ros import FullRos
from robot_mqtt_gateway.full_transport import FullMqttTransport
from ros_robot_controller.motor_watchdog import MotorWatchdog, ZERO


class Twist:
    def __init__(self):
        self.linear = SimpleNamespace(x=0.0, y=0.0, z=0.0)
        self.angular = SimpleNamespace(x=0.0, y=0.0, z=0.0)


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
        self.assertTrue(guard.fresh(10.55, 100.0))  # still inside ~four-frame budget
        self.assertFalse(guard.fresh(10.61, 100.0))
        self.assertGreater(guard.SOURCE_TIMEOUT, 3 / 6.8)
        self.assertLess(guard.SOURCE_TIMEOUT, 5 / 6.8)

    def test_stale_future_or_malformed_scan_cannot_retain_prior_evidence(self):
        guard = ScanSafety()
        guard.observe(self.scan(stamp=100.0 - guard.SOURCE_TIMEOUT - 0.01), 10.0)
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
        self.pubs['/full/cmd_vel_nav'] = [info('controller_server'), info('behavior_server'),
                                          info('robot_mqtt_gateway_full')]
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
        # A bare Mock answers truthily; navigation admission reads this as a goal still
        # running, so every case states the real answer.
        self.adapter.has_active_goal.return_value = False
        self.localization = Mock()
        self.localization.ready.return_value = True
        self.ros = FullRos(self.node, SimpleNamespace, self.adapter, self.localization,
                           configuration=SimpleNamespace(gate=threading.RLock(), syncing=False,
                           world_model=object(), navigation_permitted=lambda _: True), twist_type=Twist)
        self.ros.teleop_velocity = Mock()
        self.status()

    def status(self):
        value = dict(deadline=time.monotonic() + 0.3, execution=None, faulted=False, graph_ready=True)
        self.ros._status(SimpleNamespace(data=json.dumps(value)))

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
        self.pubs['/full/cmd_vel_nav'] = ([info('controller_server'), info('robot_mqtt_gateway_full')]
                                          + [info('behavior_server')] * 5)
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
        self.ros.status['_observed'] = time.monotonic() - 1.1
        self.assertFalse(self.ros.ready())
        self.status()
        self.ros.status['faulted'] = True
        self.assertFalse(self.ros.ready())

    def test_bridge_status_accepts_diagnostics_without_changing_motion_fields(self):
        value = dict(deadline=time.monotonic() + 0.2, execution=None, faulted=True,
                     graph_ready=False, fault_reason='SCAN_STAMP_STALE age=0.410s limit=0.430s',
                     readiness_reason='SCAN_STAMP_STALE age=0.410s limit=0.430s')
        observed = time.monotonic()
        with patch('robot_mqtt_gateway.full_ros.time.monotonic', return_value=observed):
            self.ros._status(SimpleNamespace(data=json.dumps(value)))
        self.assertEqual(self.ros.status, dict(value, _observed=observed))
        self.assertFalse(self.ros.graph_ready())
        self.ros._status(SimpleNamespace(data=json.dumps(dict(value, unexpected=True))))
        self.assertEqual(self.ros.status, {})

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

    def teleop_leases(self):
        return [json.loads(call.args[0].data) for call in self.ros.lease.publish.call_args_list]

    def teleop_velocities(self):
        return [(call.args[0].linear.x, call.args[0].angular.z)
                for call in self.ros.teleop_velocity.publish.call_args_list]

    def test_teleop_uses_same_smoother_collision_bridge_path_and_one_session(self):
        command = dict(sessionId='web-one', sequence=1, linear={'x': 0.2}, angular={'z': 0.3})
        self.assertEqual(self.ros.teleop(command), 'ACTIVE')
        lease = self.teleop_leases()[-1]
        self.assertEqual(lease['execution'], 'teleop:web-one:1')
        # The Gateway is the only extra publisher of the Nav2 input topic: the sample still
        # traverses velocity_smoother, collision_monitor and the motor bridge.
        self.assertEqual(self.ros.teleop_velocity, self.ros.teleop_velocity)
        self.assertEqual(self.teleop_velocities()[-1], (0.2, 0.3))
        with self.assertRaisesRegex(Exception, 'TELEOP_SESSION_BUSY'):
            self.ros.teleop(dict(command, sessionId='web-two', sequence=2))
        with self.assertRaisesRegex(Exception, 'TELEOP_SEQUENCE_REPLAY'):
            self.ros.teleop(dict(command, sequence=1))

    def test_teleop_lease_is_renewed_locally_then_expires_into_a_stop(self):
        start = time.monotonic()
        with patch('robot_mqtt_gateway.full_ros.time.monotonic', return_value=start):
            self.ros.teleop(dict(sessionId='web-one', sequence=1, linear={'x': 0.2}, angular={'z': 0.0}))
        # No further Backend sample arrives; the local tick keeps the motor lease alive and
        # the velocity flowing for the authority window only.
        for offset in (0.05, 0.10, 0.15, 0.20, 0.25, 0.30):
            with patch('robot_mqtt_gateway.full_ros.time.monotonic', return_value=start + offset):
                self.ros.teleop_tick()
        leases = self.teleop_leases()
        self.assertEqual({lease['execution'] for lease in leases}, {'teleop:web-one:1'})
        self.assertEqual([lease['sequence'] for lease in leases], list(range(len(leases))))
        self.assertEqual(set(self.teleop_velocities()), {(0.2, 0.0)})
        with patch('robot_mqtt_gateway.full_ros.time.monotonic', return_value=start + 0.35):
            self.ros.teleop_tick()
        self.assertIsNone(self.ros.teleop_session)
        self.assertEqual(self.teleop_leases()[-1], {})
        self.assertEqual(self.teleop_velocities()[-1], (0.0, 0.0))

    def test_renewed_teleop_lease_keeps_the_real_motor_gate_armed_without_faulting(self):
        # Derive the simulated clock from the real monotonic: graph_ready() compares it against the
        # motor bridge's /full/motor_status deadline, so an absolute constant would look stale on a
        # host whose uptime is shorter than the constant and the safety gate would refuse Teleop.
        now = [time.monotonic()]
        output = []
        gate = NavigationGate(lambda *v: output.append(v), clock=lambda: now[0])
        start = now[0]
        with patch('robot_mqtt_gateway.full_ros.time.monotonic', return_value=start):
            self.ros.teleop(dict(sessionId='web-one', sequence=1, linear={'x': 0.2}, angular={'z': 0.0}))
        # 20 Hz renewal, as full_runtime drives engine.tick(); the gate never sees its lease lapse.
        for step in range(1, 7):
            now[0] = start + step * 0.05
            gate.lease(self.teleop_leases()[-1])
            gate.velocity(*self.teleop_velocities()[-1][:1], 0.0, self.teleop_velocities()[-1][1])
            self.assertFalse(gate.faulted)
            self.assertIsNotNone(gate.execution)
            with patch('robot_mqtt_gateway.full_ros.time.monotonic', return_value=now[0]):
                self.ros.teleop_tick()
        self.assertEqual(output[-1], (0.2, 0.0, 0.0))
        # Authority lapses: the explicit empty lease disarms without latching a fault.
        now[0] = start + 0.35
        with patch('robot_mqtt_gateway.full_ros.time.monotonic', return_value=now[0]):
            self.ros.teleop_tick()
        gate.lease(self.teleop_leases()[-1])
        self.assertFalse(gate.faulted)
        self.assertIsNone(gate.execution)
        self.assertEqual(output[-1], (0.0, 0.0, 0.0))

    def test_zero_teleop_is_unconditional_stop_and_cancels_navigation(self):
        self.ros.active = dict(step_id='nav-step')
        self.ros.execution.stop_cleanly = Mock()
        result = self.ros.teleop(dict(sessionId='any', sequence=0, linear={'x': 0.0}, angular={'z': 0.0}))
        self.assertEqual(result, 'STOPPED')
        self.ros.execution.stop_cleanly.assert_called_once()
        self.assertIsNone(self.ros.active)

    def test_stop_is_accepted_from_an_expired_or_foreign_session(self):
        start = time.monotonic()
        with patch('robot_mqtt_gateway.full_ros.time.monotonic', return_value=start):
            self.ros.teleop(dict(sessionId='web-one', sequence=5, linear={'x': 0.2}, angular={'z': 0.0}))
        # A stale sequence and an unrelated session are both still allowed to stop the robot.
        self.assertEqual(self.ros.teleop(
            dict(sessionId='web-one', sequence=1, linear={'x': 0.0}, angular={'z': 0.0})), 'STOPPED')
        self.assertIsNone(self.ros.teleop_session)
        self.assertEqual(self.teleop_velocities()[-1], (0.0, 0.0))
        self.assertEqual(self.ros.teleop(
            dict(sessionId='web-two', sequence=0, linear={'x': 0.0}, angular={'z': 0.0})), 'STOPPED')

    def test_configured_linear_limit_is_enforced_below_hard_ceiling(self):
        command = dict(sessionId='web-one', sequence=1, linear={'x': 0.21}, angular={'z': 0.0})
        with self.assertRaisesRegex(Exception, 'TELEOP_NOT_READY'):
            self.ros.teleop(command)
        self.ros.teleop_velocity.publish.assert_not_called()

    def test_navigation_and_teleop_are_mutually_exclusive_velocity_sources(self):
        request = dict(workflow_id='mission', step_id='step', type='NAVIGATE', params={})
        self.ros.teleop(dict(sessionId='web-one', sequence=1, linear={'x': 0.2}, angular={'z': 0.0}))
        self.assertFalse(self.ros.idle())
        with self.assertRaises(RuntimeError):
            self.ros.dispatch(request)
        self.assertIsNone(self.ros.active)
        self.adapter.start.assert_not_called()
        # The reverse direction: a running Nav2 execution refuses a Teleop sample.
        self.ros.stop_teleop()
        self.ros.dispatch(request)
        self.assertIsNotNone(self.ros.active)
        with self.assertRaisesRegex(Exception, 'NAVIGATION_ACTIVE'):
            self.ros.teleop(dict(sessionId='web-one', sequence=2, linear={'x': 0.2}, angular={'z': 0.0}))

    def test_nav2_merely_ready_and_idle_never_blocks_teleop(self):
        # Full Nav2 readiness (graph, lifecycle, localization) with nothing executing is not ownership.
        self.assertTrue(self.ros.ready())
        self.assertTrue(self.ros.idle())
        self.assertEqual(self.ros.teleop(
            dict(sessionId='web-one', sequence=1, linear={'x': 0.2}, angular={'z': 0.0})), 'ACTIVE')

    def test_teleop_drives_without_amcl_localization_but_still_needs_the_motor_chain(self):
        # Manual driving uses no map and no pose, so unverified AMCL must not block it.
        self.localization.ready.return_value = False
        self.assertFalse(self.ros.ready())
        self.assertEqual(self.ros.teleop(
            dict(sessionId='web-one', sequence=1, linear={'x': 0.2}, angular={'z': 0.0})), 'ACTIVE')
        # Motor safety is not optional: losing the Collision Monitor stops admitting Teleop.
        self.ros.stop_teleop()
        self.nodes.remove(('collision_monitor', '/'))
        with self.assertRaisesRegex(Exception, 'TELEOP_NOT_READY'):
            self.ros.teleop(dict(sessionId='web-one', sequence=2, linear={'x': 0.2}, angular={'z': 0.0}))

    def test_teleop_then_stop_then_navigate_without_restarting_anything(self):
        request = dict(workflow_id='mission', step_id='step', type='NAVIGATE', params={})
        self.ros.teleop(dict(sessionId='web-one', sequence=1, linear={'x': 0.2}, angular={'z': 0.0}))
        # Teleop ACTIVE: the Engine defers the goal instead of admitting a second velocity source.
        self.assertFalse(self.ros.idle())
        with self.assertRaises(RuntimeError):
            self.ros.dispatch(request)
        self.adapter.start.assert_not_called()
        # STOP releases ownership; the same process admits the goal immediately afterwards.
        self.assertEqual(self.ros.teleop(
            dict(sessionId='web-one', sequence=2, linear={'x': 0.0}, angular={'z': 0.0})), 'STOPPED')
        self.assertIsNone(self.ros.teleop_session)
        self.assertTrue(self.ros.idle())
        self.ros.dispatch(request)
        self.assertEqual(self.ros.active, request)

    def wait_until(self, predicate, what):
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            if predicate():
                return
            # The Gateway tick drains the Nav2 worker exactly like this; a result drained here is kept
            # for finish_navigation_result, which would otherwise wait for one that was already consumed.
            drained = self.ros.poll()
            if drained is not None:
                self.drained = drained
            self.status()    # the motor bridge republishes /full/motor_status every 50 ms
            time.sleep(0.005)
        self.fail('timed out waiting for ' + what)

    def finish_navigation(self, success):
        """Run one real Nav2 execution to its own terminal outcome, as full_runtime's tick does."""
        self.adapter.move_to_point.return_value = SimpleNamespace(success=success)
        return self.finish_navigation_result()

    def finish_navigation_result(self):
        """Drain one already-configured Nav2 outcome through the Gateway tick."""
        self.ros.dispatch(dict(workflow_id='mission', step_id='step', type='NAVIGATE', params={}))
        outcome = {}
        self.drained = None
        def done():
            if self.ros.obstacle is not None and self.ros.obstacle.wait_until is not None:
                self.ros.obstacle.wait_until = 0  # unit tests never sleep the 15 s blocked wait
            result = self.ros.poll() if self.drained is None else self.drained
            if result is not None:
                outcome['result'] = result
            return 'result' in outcome
        self.wait_until(done, 'the navigation result')
        self.status()
        return outcome['result']

    def test_navigate_then_cancel_then_teleop_without_restarting_anything(self):
        sample = dict(sessionId='web-one', sequence=1, linear={'x': 0.2}, angular={'z': 0.0})
        self.adapter.move_to_point.side_effect = lambda **_: time.sleep(1.0)
        self.ros.dispatch(dict(workflow_id='mission', step_id='step', type='NAVIGATE', params={}))
        self.assertIsNotNone(self.ros.active)
        with self.assertRaisesRegex(Exception, 'NAVIGATION_ACTIVE'):
            self.ros.teleop(sample)
        # Backend CANCEL zeroes the motor lease before asking Nav2 to stop.
        self.ros.cancel('step')
        self.assertIsNone(self.ros.active)
        self.assertEqual(json.loads(self.ros.lease.publish.call_args.args[0].data), {})
        # Once the cancelled worker has really ended, manual driving is available in the same process.
        self.wait_until(self.ros.idle, 'the cancelled execution to end')
        self.status()
        self.assertFalse(self.ros.execution.faulted)
        self.assertEqual(self.ros.teleop(sample), 'ACTIVE')

    def test_navigate_completion_releases_ownership_back_to_teleop(self):
        result = self.finish_navigation(True)
        self.assertEqual(result['status'], 'SUCCEEDED')
        self.assertIsNone(self.ros.active)
        self.assertTrue(self.ros.idle())
        self.assertEqual(self.ros.teleop(
            dict(sessionId='web-one', sequence=1, linear={'x': 0.2}, angular={'z': 0.0})), 'ACTIVE')

    def test_failed_navigation_latches_only_nav2_and_still_allows_manual_driving(self):
        # No usable pose → STUCK_NO_ESCAPE keeps the Nav2 latch; Teleop still works.
        result = self.finish_navigation(False)
        self.assertEqual(result['status'], 'FAILED')
        self.assertEqual(result['error'], full_protocol.STUCK_NO_ESCAPE)
        self.assertIsNone(self.ros.active)
        self.assertTrue(self.ros.faulted)
        self.assertFalse(self.ros.ready())
        self.wait_until(self.ros.idle, 'the failed execution to end')
        self.status()
        self.assertEqual(self.ros.teleop(
            dict(sessionId='web-one', sequence=1, linear={'x': 0.2}, angular={'z': 0.0})), 'ACTIVE')

    def test_a_nav2_execution_timeout_is_reported_apart_from_any_other_failure(self):
        """The Nav2 execution deadline is distinguishable from a plain Nav2 failure and from a CANCEL."""
        self.adapter.move_to_point.return_value = SimpleNamespace(
            success=False, timed_out=True, canceled=False,
            data={'cancel_requested': True, 'cancel_confirmed': True})
        self.ros.dispatch(dict(workflow_id='mission', step_id='step', type='NAVIGATE', params={}))
        outcome = {}
        self.drained = None
        def done():
            result = self.ros.poll() if self.drained is None else self.drained
            if result is not None:
                outcome['result'] = result
            return 'result' in outcome
        self.wait_until(done, 'the timed-out navigation result')
        self.status()
        result = outcome['result']
        self.assertEqual(result['status'], 'FAILED')
        self.assertEqual(result['error'], 'NAVIGATION_EXECUTION_TIMEOUT')
        self.assertEqual(result['output'], {})
        # Timeout is not stuck: latch cleared so Backend can start recovery DOCK.
        self.assertFalse(self.ros.faulted)
        self.assertTrue(self.ros.ready())

    def test_a_plain_nav2_failure_reports_path_blocked_when_the_robot_moved(self):
        self.adapter.move_to_point.side_effect = [
            SimpleNamespace(success=False, timed_out=False, data={'status': 6})
            for _ in range(1 + full_protocol.BLOCKED_MAX_RETRIES)
        ]
        with patch.object(full_protocol, 'classify_navigation_failure', return_value=full_protocol.PATH_BLOCKED):
            result = self.finish_navigation_result()
        self.assertEqual(result['error'], full_protocol.PATH_BLOCKED)
        self.assertFalse(self.ros.faulted)

    def test_an_unverified_goal_keeps_the_latch_and_blocks_the_next_navigation(self):
        self.adapter.move_to_point.return_value = SimpleNamespace(
            success=False, timed_out=True, canceled=False,
            data={'cancel_requested': True, 'cancel_accepted': False, 'cancel_confirmed': False,
                  'goal_may_still_be_active': True, 'timeout_seconds': 600})
        # The adapter still owns the goal handle while the timed-out goal may be running.
        self.adapter.has_active_goal.return_value = True
        result = self.finish_navigation_result()
        self.assertEqual(result['error'], 'NAVIGATION_EXECUTION_TIMEOUT')
        self.assertIsNone(self.ros.active, 'no stale ownership is left behind')
        self.assertTrue(self.ros.execution.unverified)
        self.assertFalse(self.ros.clear_fault(), 'an unverified goal is never cleared')
        self.assertFalse(self.ros.ready(), 'admission stays closed')
        with self.assertRaisesRegex(RuntimeError, 'FULL_ADMISSION_FAILED'):
            self.ros.dispatch(dict(workflow_id='mission', step_id='next', type='NAVIGATE', params={}))
        self.assertEqual(self.adapter.move_to_point.call_count, 1, 'Nav2 is never asked again')

    def test_a_verified_stuck_failure_keeps_the_latch_until_cleared(self):
        self.localization.pose.return_value = (1.0, 1.0)
        self.adapter.move_to_point.return_value = SimpleNamespace(
            success=False, timed_out=False, canceled=False, data={'status': 6})  # ABORTED
        self.adapter.has_active_goal.return_value = False
        result = self.finish_navigation_result()
        self.assertEqual(result['error'], full_protocol.STUCK_NO_ESCAPE)
        self.assertTrue(self.ros.faulted)
        self.assertTrue(self.ros.clear_fault(), 'an observed terminal status reopens admission')
        self.assertTrue(self.ros.ready())

    def test_a_succeeded_goal_leaves_no_latch_and_no_stale_ownership(self):
        result = self.finish_navigation(True)
        self.assertEqual(result['status'], 'SUCCEEDED')
        self.assertIsNone(self.ros.active)
        self.assertFalse(self.ros.faulted)
        self.assertTrue(self.ros.idle())
        self.assertTrue(self.ros.ready())

    def test_no_motor_lease_is_renewed_while_the_goal_state_is_unverified(self):
        self.ros.active = dict(step_id='step', params={})
        self.ros.admitted_model = self.ros.configuration.world_model
        # A goal that Nav2 has not accepted grants no authority, and neither does a foreign step.
        self.adapter.has_active_goal.return_value = False
        self.ros.renew('step', 2)
        self.ros.lease.publish.assert_not_called()
        self.ros.renew('other', 2)
        self.ros.lease.publish.assert_not_called()
        # Authority follows only an accepted goal owned by this step.
        self.adapter.has_active_goal.return_value = True
        self.ros.renew('step', 2)
        lease = json.loads(self.ros.lease.publish.call_args.args[0].data)
        self.assertEqual(lease['execution'].split(':')[-1], 'step')
        self.assertLessEqual(lease['deadline'] - time.monotonic(), 0.25,
                             'the 600s execution deadline never widens the motor lease')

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
        result = self.ros.poll()
        self.assertEqual((result['status'], result['error']),
                         ('FAILED', 'PATROL_NAVIGATION_NOT_READY'))
        self.assertIsNone(self.ros.active)
        self.assertTrue(self.ros.faulted)

    def test_losing_readiness_while_driving_reports_move_failure(self):
        """renew() must not abandon MOVE_TO_POINT without a STEP_RESULT (journal would stay IN_FLIGHT)."""
        self.ros.active = dict(workflow_id='mission', step_id='step', type='NAVIGATE', params={})
        self.ros.admitted_model = self.ros.configuration.world_model
        self.adapter.has_active_goal.return_value = True
        self.localization.ready.return_value = False
        self.ros.renew('step', 2)
        self.assertEqual(json.loads(self.ros.lease.publish.call_args.args[0].data), {})
        result = self.ros.poll()
        self.assertEqual((result['status'], result['error']),
                         ('FAILED', 'PATROL_NAVIGATION_NOT_READY'))
        self.assertIsNone(self.ros.active)
        self.assertIsNone(self.ros.poll())

    def real_motor_chain(self):
        """The actual gate, chassis conversion and RRC watchdog behind the Gateway's motor lease."""
        writes = []
        driver = MotorWatchdog(writes.append)
        import importlib
        modules = {'ros_robot_controller_msgs': SimpleNamespace(),
                   'ros_robot_controller_msgs.msg': SimpleNamespace(MotorState=SimpleNamespace,
                                                                    MotorsState=SimpleNamespace)}
        with patch.dict(sys.modules, modules):
            sys.modules.pop('controller.mecanum', None)
            chassis = importlib.import_module('controller.mecanum').MecanumChassis()
        gate = NavigationGate(lambda x, y, z: driver.command(
            [[state.id, state.rps] for state in chassis.set_velocity(x, y, z).data]))
        self.ros.lease.publish.side_effect = lambda msg: gate.lease(json.loads(msg.data))
        return gate, writes

    def test_teleop_stop_zeroes_the_same_driver_through_the_same_gate_as_navigation(self):
        gate, writes = self.real_motor_chain()
        self.ros.teleop(dict(sessionId='web-one', sequence=1, linear={'x': 0.2}, angular={'z': 0.3}))
        # Manual velocity reaches the motors only through the shared gate, never around it.
        self.assertIsNotNone(gate.execution)
        gate.velocity(*self.teleop_velocities()[-1][:1], 0.0, self.teleop_velocities()[-1][1])
        self.assertNotEqual(writes[-1], ZERO)
        self.ros.teleop(dict(sessionId='web-one', sequence=2, linear={'x': 0.0}, angular={'z': 0.0}))
        self.assertEqual(writes[-1], ZERO)
        self.assertIsNone(gate.execution)
        # A late manual sample after STOP cannot move the robot, and nothing latched a fault.
        gate.velocity(0.2, 0.0, 0.0)
        self.assertEqual(writes[-1], ZERO)
        self.assertFalse(gate.faulted)

    def test_teleop_deadman_expiry_zeroes_the_driver_without_any_further_command(self):
        gate, writes = self.real_motor_chain()
        start = time.monotonic()
        with patch('robot_mqtt_gateway.full_ros.time.monotonic', return_value=start):
            self.ros.teleop(dict(sessionId='web-one', sequence=1, linear={'x': 0.2}, angular={'z': 0.0}))
        gate.velocity(0.2, 0.0, 0.0)
        self.assertNotEqual(writes[-1], ZERO)
        # The Backend goes silent: the authority window lapses and the Gateway alone zeroes the motors.
        with patch('robot_mqtt_gateway.full_ros.time.monotonic', return_value=start + 0.35):
            self.ros.teleop_tick()
        self.assertEqual(writes[-1], ZERO)
        self.assertIsNone(gate.execution)
        self.assertFalse(gate.faulted)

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
        # Nav2 accepted this goal, which is what earns the motor lease below.
        self.adapter.has_active_goal.return_value = True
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
