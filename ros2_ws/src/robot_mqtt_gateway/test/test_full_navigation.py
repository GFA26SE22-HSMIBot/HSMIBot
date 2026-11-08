"""FULL-01D offline fault injection: no ROS runtime, sockets or devices."""

from dataclasses import replace
import contextlib
import io
import json
import math
from pathlib import Path
import sys
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from helpers import GatewayCase, ROOT, command, result_ack

for relative in ('robot_agent', 'driver/controller', 'driver/ros_robot_controller'):
    sys.path.insert(0, str(ROOT / 'ros2_ws/src' / relative))

from controller.navigation_gate import NavigationGate
from robot_agent.full_navigation import NavigationExecution
from ros_robot_controller.motor_watchdog import MotorWatchdog, ZERO
from robot_mqtt_gateway import full_protocol
from robot_mqtt_gateway.config import Config, FullAuthority
from robot_mqtt_gateway.full_engine import FullEngine
from robot_mqtt_gateway.full_runtime import main, owner_lock
from robot_mqtt_gateway.protocol import Rejected, canonical, validate as wait_validate


class ParametersTests(unittest.TestCase):
    def setUp(self):
        self.params = dict(x=1.0, y=2.0, yaw=0.0, timeout_seconds=10)

    def test_valid_pose_has_bounded_defaults(self):
        value = full_protocol.parameters(self.params)
        self.assertEqual(value['max_speed'], 0.2)
        self.assertEqual(value['frame_id'], 'map')

    def test_invalid_coordinates_and_yaw_rejected(self):
        for key in ('x', 'y', 'yaw'):
            for bad in (True, None, '1', float('nan'), float('inf'), -float('inf'), 10**400):
                with self.subTest(key=key, bad=str(bad)), self.assertRaises(Rejected):
                    full_protocol.parameters(dict(self.params, **{key: bad}))

    def test_invalid_frame_unknown_fields_and_missing_fields_rejected(self):
        for value in (None, {}, dict(self.params, extra=1), dict(self.params, frame_id='odom'),
                      dict(self.params, frame_id=True)):
            with self.subTest(value=value), self.assertRaises(Rejected):
                full_protocol.parameters(value)

    def test_invalid_timeout_rejected(self):
        for value in (True, 0, -1, 121, 1.0, '10', float('nan')):
            with self.subTest(value=value), self.assertRaises(Rejected):
                full_protocol.parameters(dict(self.params, timeout_seconds=value))

    def test_invalid_speed_rejected(self):
        for value in (True, 0, -0.1, 0.201, '0.1', float('nan'), float('inf')):
            with self.subTest(value=value), self.assertRaises(Rejected):
                full_protocol.parameters(dict(self.params, max_speed=value))

    def test_full_profile_accepts_wait_but_the_wait_profile_never_accepts_navigation(self):
        from helpers import Clock
        wait = command(Clock())
        nav = dict(wait, stepType='NAVIGATE', action='MOVE_TO_POINT', input=self.params)
        self.assertEqual(full_protocol.validate(nav), nav)
        self.assertEqual(full_protocol.validate(wait), wait)
        with self.assertRaises(Rejected):
            wait_validate(nav)
        for kind, action in (('NAVIGATE', 'PATROL'), ('EXECUTE_ACTION', 'MOVE_TO_POINT'),
                             ('EXECUTE_ACTION', 'CAPTURE_MEDIA'), ('SENSE_AND_DETECT', 'PLAY_AUDIO')):
            with self.assertRaises(Rejected):
                full_protocol.validate(dict(nav, stepType=kind, action=action))

    def test_full_envelope_keeps_strict_ids_and_ack_shapes(self):
        from helpers import Clock
        nav = command(Clock(), stepType='NAVIGATE', action='MOVE_TO_POINT', input=self.params)
        for key in ('commandId', 'missionId', 'missionStepId'):
            for value in (True, '1', 1.0, 0, 2**63):
                with self.assertRaises(Rejected):
                    full_protocol.validate(dict(nav, **{key: value}))
        for kind, status in (('COMMAND_ACK', 'RECEIVED'), ('RESULT_ACK', 'ACCEPTED')):
            ack = full_protocol.message(nav, kind, status=status)
            self.assertEqual(wait_validate(ack), ack)


class GateTests(unittest.TestCase):
    def setUp(self):
        self.now, self.out = 100.0, []
        self.gate = NavigationGate(lambda *v: self.out.append(v), clock=lambda: self.now)

    def arm(self, sequence=1, execution='owned-step'):
        self.gate.lease(dict(execution=execution, sequence=sequence, deadline=self.now + 0.25))

    def test_bringup_and_unrelated_goals_stay_disarmed(self):
        for _ in range(4):
            self.gate.velocity(0.2, 0, 0.5)
            self.gate.tick()
        self.assertIsNone(self.gate.execution)
        self.assertTrue(all(value == (0, 0, 0) for value in self.out))

    def test_vector_speed_and_angular_speed_are_capped(self):
        self.arm()
        self.gate.velocity(2, -2, 10)
        x, y, z = self.out[-1]
        self.assertAlmostEqual(math.hypot(x, y), 0.2)
        self.assertEqual(z, 0.5)
        self.gate.velocity(-2, 2, -10)
        self.assertEqual(self.out[-1][2], -0.5)

    def test_nonfinite_or_unsupported_axes_zero_and_latch(self):
        for bad in (math.nan, math.inf, -math.inf):
            for axis in range(6):
                self.setUp()
                self.arm()
                velocity = [0.1, 0.0, 0.0, 0.0, 0.0, 0.0]
                velocity[axis] = bad
                self.gate.velocity(*velocity[:3], unused=velocity[3:])
                self.assertEqual(self.out[-1], (0, 0, 0))
                self.assertTrue(self.gate.faulted)
        self.setUp()
        self.arm()
        self.gate.velocity(0, 0, 0, unused=(0.1, 0, 0))
        self.assertTrue(self.gate.faulted)

    def test_command_timeout_independent_of_renewed_authority(self):
        self.arm()
        self.gate.velocity(0.1, 0, 0)
        self.now += 0.2
        self.arm(sequence=2)
        self.now += 0.051
        self.gate.tick()
        self.assertTrue(self.gate.faulted)
        self.assertEqual(self.out[-1], (0, 0, 0))

    def test_authority_timeout_despite_fresh_velocity(self):
        self.arm()
        self.now += 0.2
        self.gate.velocity(0.1, 0, 0)
        self.now += 0.051
        self.gate.velocity(0.1, 0, 0)
        self.assertEqual(self.out[-1], (0, 0, 0))
        self.assertTrue(self.gate.faulted)

    def test_cancel_zero_retires_token_and_allows_only_new_execution(self):
        self.arm()
        self.gate.velocity(0.1, 0, 0)
        self.gate.lease({})
        self.assertEqual(self.out[-1], (0, 0, 0))
        self.arm(sequence=2)
        self.assertIsNone(self.gate.execution)
        self.arm(execution='new-step')
        self.assertEqual(self.gate.execution, 'new-step')

    def test_delayed_lease_cannot_revive_expired_execution(self):
        self.arm()
        self.now += 0.251
        self.arm(sequence=2)
        self.assertIsNone(self.gate.execution)
        self.assertTrue(self.gate.faulted)

    def test_bad_or_replayed_lease_fails_closed(self):
        for bad in ({'execution': 'x'}, dict(execution='x', sequence=True, deadline=100.2),
                    dict(execution='x', sequence=1, deadline=math.inf),
                    dict(execution='x', sequence=1, deadline=100.5)):
            self.gate.lease(bad)
            self.assertIsNone(self.gate.execution)
        self.arm()
        self.arm()
        self.assertTrue(self.gate.faulted)


class WatchdogTests(unittest.TestCase):
    def setUp(self):
        self.now, self.writes = 0.0, []
        self.driver = MotorWatchdog(self.writes.append, clock=lambda: self.now)
        self.pairs = [[1, 0.5], [2, 0.5], [3, -0.5], [4, -0.5]]

    def test_no_commands_and_startup_are_zero(self):
        self.driver.tick()
        self.assertEqual(self.writes, [ZERO, ZERO])

    def test_bridge_death_stops_all_four_without_ros_callback(self):
        self.driver.command(self.pairs)
        self.now = 0.349
        self.driver.tick()
        self.assertEqual(self.writes[-1], self.pairs)
        self.now = 0.351
        self.driver.tick()
        self.assertEqual(self.writes[-1], ZERO)

    def test_bad_motor_commands_and_unauthorized_source_do_not_refresh(self):
        for pairs in (self.pairs[:3], [[1, 1]] * 4,
                      [[1, math.nan], *self.pairs[1:]],
                      [[1, math.inf], *self.pairs[1:]],
                      [[1, 2.01], *self.pairs[1:]]):
            self.assertFalse(self.driver.command(pairs))
            self.assertEqual(self.writes[-1], ZERO)
            self.assertIsNone(self.driver.last)
        self.assertFalse(self.driver.command(self.pairs, authorized=False))

    def test_shutdown_and_post_close_commands_stay_zero(self):
        self.driver.command(self.pairs)
        self.driver.close()
        self.assertEqual(self.writes[-1], ZERO)
        self.assertFalse(self.driver.command(self.pairs))

    def test_serial_failure_never_refreshes_watchdog(self):
        self.driver.write = Mock(side_effect=OSError('offline injected failure'))
        with self.assertRaises(OSError):
            self.driver.command(self.pairs)
        self.assertIsNone(self.driver.last)
        self.driver.write = self.writes.append
        self.driver.tick()
        self.assertEqual(self.writes[-1], ZERO)

    def test_watchdog_bounds_cannot_be_disabled(self):
        for timeout in (0, -1, 0.51, math.nan, math.inf):
            with self.assertRaises(ValueError):
                MotorWatchdog(self.writes.append, timeout=timeout)


class FullEngineTests(GatewayCase):
    def setUp(self):
        super().setUp()
        self.config = replace(self.config, profile='full_navigation')
        self.ros.faulted = False
        self.ros.stops, self.ros.leases, self.ros.result = [], [], None
        def stop(step=None, fault=False):
            self.ros.stops.append((step, fault))
            if step is None or any(r['step_id'] == step for r in self.ros.requests):
                self.ros.faulted |= fault
        self.ros.stop = stop
        self.ros.renew = lambda *args: self.ros.leases.append(args)
        self.ros.poll = lambda: self.ros.result
        self.engine = FullEngine(self.config, self.journal, self.transport, self.ros, self.authority,
            clock=lambda: self.clock.wall, monotonic=lambda: self.clock.mono)
        self.cmd = command(self.clock, stepType='NAVIGATE', action='MOVE_TO_POINT',
                           input=dict(x=1.0, y=2.0, yaw=0.0, timeout_seconds=10))

    def success(self, value=None):
        request = value or self.ros.requests[-1]
        return dict(workflow_id=request['workflow_id'], step_id=request['step_id'],
                    status='SUCCEEDED', output={'action': 'MOVE_TO_POINT'}, error=None)

    def test_active_teleop_defers_a_navigation_step_instead_of_failing_it(self):
        # ACTIVE Teleop owns motion, so the Gateway must not admit a second velocity source...
        self.ros.idle = lambda: False
        self.receive()
        self.engine.tick()
        self.assertFalse(self.ros.requests)
        # ...but the step stays queued and un-failed: no Mission is lost to a held key.
        row = self.journal.get(self.cmd['commandId'])
        self.assertEqual(row['state'], 'RECEIVED')
        self.assertIsNone(row['result'])
        # Teleop STOP or its deadman releases ownership; the very next tick dispatches.
        self.ros.idle = lambda: True
        self.engine.tick()
        self.assertEqual(len(self.ros.requests), 1)
        self.assertEqual(self.journal.get(self.cmd['commandId'])['state'], 'IN_FLIGHT')

    def test_no_command_means_no_dispatch_or_lease(self):
        self.engine.tick()
        self.assertFalse(self.ros.requests)
        self.assertFalse(self.ros.leases)

    def test_valid_backend_command_dispatches_existing_agent_options_once(self):
        request = self.dispatch()
        self.assertEqual((request['type'], request['action']), ('NAVIGATE', 'MOVE_TO_POINT'))
        self.assertEqual(request['params']['max_speed'], 0.2)
        self.assertEqual(len(self.ros.leases), 1)

    def test_duplicate_renews_authority_without_second_goal(self):
        self.dispatch()
        for _ in range(8):
            self.clock.advance(0.5)
            self.receive()
            self.engine.tick()
        self.assertEqual(len(self.ros.requests), 1)
        self.assertEqual(self.journal.get(1)['state'], 'IN_FLIGHT')

    def test_navigation_renews_the_lease_past_timeout_until_nav2_returns(self):
        self.dispatch()
        leases = len(self.ros.leases)
        self.clock.advance(5)
        self.engine.tick()
        self.assertEqual(self.journal.get(1)['state'], 'IN_FLIGHT')
        self.assertGreater(len(self.ros.leases), leases, 'the Gateway renews the local motor lease itself')
        self.assertEqual(self.ros.leases[-1][1], 1.0)
        # timeout_seconds and expiresAt are not a travel limit.
        self.clock.advance(30)
        self.engine.tick()
        self.assertEqual(self.journal.get(1)['state'], 'IN_FLIGHT')
        self.assertIsNone(self.journal.get(1)['result'])
        self.assertEqual(self.ros.leases[-1][1], 1.0)
        self.assertEqual(len(self.ros.requests), 1)
        self.engine.ros_result(canonical(self.success()))
        timing = self.journal.execution_timing(1)
        self.assertIsNotNone(timing['started'])
        self.assertIsNotNone(timing['completed'])
        self.assertGreater(float(timing['duration']), 30)

    def test_conflicting_duplicate_is_rejected_and_changes_nothing(self):
        self.dispatch()
        self.clock.advance(1)
        with self.assertRaises(Rejected):
            self.receive(dict(self.cmd, input=dict(self.cmd['input'], x=4.0)))
        self.engine.tick()
        self.assertEqual(self.journal.get(1)['state'], 'IN_FLIGHT')
        self.assertEqual(len(self.ros.requests), 1)

    def test_steps_of_the_same_mission_queue_and_run_in_order(self):
        self.dispatch()
        second = dict(self.cmd, commandId=2, missionStepId=4)
        self.receive(second)
        self.engine.tick()
        self.assertEqual(self.journal.get(2)['state'], 'RECEIVED')
        self.assertEqual(len(self.ros.requests), 1, 'never two executions at once')
        self.engine.ros_result(canonical(self.success()))
        self.engine.tick()
        self.assertEqual(self.journal.get(1)['state'], 'RESULT')
        self.assertEqual(len(self.ros.requests), 2)
        self.assertEqual(self.journal.get(2)['state'], 'IN_FLIGHT')

    def test_a_failed_navigation_blocks_only_its_own_mission(self):
        self.dispatch()
        self.ros.faulted = True  # e.g. Nav2 aborted the goal
        self.engine.failure(self.journal.get(1), 'NAV2_EXECUTION_FAILED')
        self.ros.clear_fault = lambda: not setattr(self.ros, 'faulted', False)
        nxt = dict(self.cmd, commandId=2, missionId=3, missionStepId=4)
        self.receive(nxt)
        self.assertEqual(self.journal.get(2)['state'], 'RECEIVED')
        self.engine.tick()
        self.assertEqual(len(self.ros.requests), 2)

    def test_a_clock_step_while_idle_does_not_block_later_commands(self):
        self.clock.wall += 3600  # NTP steps the wall clock after the Gateway started
        self.cmd['expiresAt'] = command(self.clock)['expiresAt']
        self.engine.tick()
        self.receive()
        self.engine.tick()
        self.assertEqual(len(self.ros.requests), 1)

    def test_another_mission_is_rejected_while_one_runs(self):
        self.dispatch()
        with self.assertRaises(Rejected):
            self.receive(dict(self.cmd, commandId=2, missionId=99, missionStepId=4))
        self.assertIsNone(self.journal.get(2))

    def workflow(self, *commands, **changes):
        value = dict(schemaVersion=2, type='WORKFLOW', robotId='hsmibot', missionId=commands[0]['missionId'],
                     commands=list(commands))
        value.update(changes)
        return json.dumps(value, separators=(',', ':'))

    def test_workflow_message_queues_every_step_and_acks_each(self):
        wait = command(self.clock, commandId=2, missionStepId=4)
        self.receive(raw=self.workflow(self.cmd, wait))
        self.assertEqual([self.journal.get(i)['state'] for i in (1, 2)], ['RECEIVED', 'RECEIVED'])
        self.assertEqual([ack['commandId'] for ack in self.published('COMMAND_ACK')], [1, 2])
        # The Backend resends the same message until it sees the ACKs: no second execution.
        self.receive(raw=self.workflow(self.cmd, wait))
        self.engine.tick()
        self.assertEqual(len(self.ros.requests), 1)
        self.assertEqual(self.ros.requests[0]['action'], 'MOVE_TO_POINT')

    def test_failed_step_stops_the_rest_of_the_workflow(self):
        wait = command(self.clock, commandId=2, missionStepId=4)
        self.receive(raw=self.workflow(self.cmd, wait))
        self.engine.tick()
        request = self.ros.requests[-1]
        self.engine.ros_result(canonical(dict(workflow_id=request['workflow_id'], step_id=request['step_id'],
            status='FAILED', output={}, error='NAV2_EXECUTION_FAILED')))
        self.engine.tick()
        self.assertEqual(json.loads(self.journal.get(1)['result'])['error'], 'NAV2_EXECUTION_FAILED')
        self.assertEqual(json.loads(self.journal.get(2)['result'])['error'], 'PREVIOUS_STEP_FAILED')
        self.assertEqual(len(self.ros.requests), 1)

    def test_invalid_workflow_queues_nothing(self):
        wait = command(self.clock, commandId=2, missionStepId=4)
        for raw in (self.workflow(self.cmd, dict(wait, missionId=7)), self.workflow(wait, self.cmd),
                    self.workflow(self.cmd, extra=1), self.workflow(self.cmd, dict(wait, action='PATROL'))):
            with self.assertRaises(Rejected):
                self.receive(raw=raw)
        self.assertIsNone(self.journal.get(1))
        self.assertFalse(self.transport.publications)

    def test_mqtt_disconnect_revokes_and_reconnect_does_not_resume(self):
        self.dispatch()
        self.transport.ready = False
        self.engine.tick()
        self.assertTrue(self.ros.stops[-1][1])
        self.transport.ready, self.transport.epoch = True, 3
        self.receive()
        self.engine.tick()
        self.assertEqual(len(self.ros.requests), 1)

    def test_authority_or_graph_loss_revokes_before_result_commit(self):
        self.dispatch()
        def commit(ident, value):
            self.assertTrue(self.ros.stops[-1][1])
            raise OSError('injected disk failure')
        self.journal.result = commit
        self.authority.permits = lambda: False
        with self.assertRaises(OSError):
            self.engine.tick()

    def test_nav2_failure_latch_keeps_actual_error_instead_of_graph_isolation(self):
        request = self.dispatch()
        # Live Pi 2026-10-29: the worker's own failure latch made ready() false
        # one tick before its actual result was read.
        self.ros.ready = lambda: False
        self.engine.tick()
        self.assertEqual(self.journal.get(1)['state'], 'IN_FLIGHT')
        self.engine.ros_result(canonical(dict(workflow_id=request['workflow_id'], step_id=request['step_id'],
            status='FAILED', output={}, error='NAV2_EXECUTION_FAILED')))
        self.assertEqual(json.loads(self.journal.get(1)['result'])['error'], 'NAV2_EXECUTION_FAILED')

    def test_graph_loss_cancels_inflight(self):
        self.dispatch()
        self.ros.is_ready = False
        self.engine.tick()
        self.assertEqual(json.loads(self.journal.get(1)['result'])['error'], 'ROS_GRAPH_ISOLATION_LOST')

    def test_fresh_duplicates_do_not_timeout_a_move(self):
        self.cmd['input']['timeout_seconds'] = 1
        self.dispatch()
        self.clock.advance(30)
        self.receive()
        self.engine.tick()
        self.assertEqual(self.journal.get(1)['state'], 'IN_FLIGHT')
        self.assertIsNone(self.journal.get(1)['result'])

    def test_second_move_waits_and_is_not_expired_by_the_first_deadline(self):
        self.cmd['expiresAt'] = command(self.clock)['expiresAt']  # wall + 30s
        self.dispatch()
        second = dict(self.cmd, commandId=2, missionStepId=4)
        self.receive(second)
        self.clock.advance(40)
        self.engine.tick()
        self.assertEqual(self.journal.get(1)['state'], 'IN_FLIGHT')
        self.assertEqual(self.journal.get(2)['state'], 'RECEIVED')
        self.assertIsNone(self.journal.get(2)['result'])
        self.assertEqual(len(self.ros.requests), 1)
        self.engine.ros_result(canonical(self.success()))
        self.engine.tick()
        self.assertEqual(self.journal.get(1)['state'], 'RESULT')
        self.assertEqual(self.journal.get(2)['state'], 'IN_FLIGHT')
        self.assertEqual(len(self.ros.requests), 2)

    def test_success_persists_and_duplicate_replays_without_goal(self):
        self.dispatch()
        self.engine.ros_result(canonical(self.success()))
        result = self.journal.get(1)['result']
        self.receive()
        self.assertEqual(self.journal.get(1)['result'], result)
        self.assertEqual(len(self.ros.requests), 1)
        self.receive(result_ack(self.cmd), kind='RESULT_ACK')
        self.assertEqual(self.journal.get(1)['state'], 'ACKED')

    def test_controlled_shutdown_revokes_authority(self):
        self.dispatch()
        self.engine.close()
        self.assertEqual(self.ros.stops[-1], (None, True))
        with self.assertRaises(Rejected):
            self.receive()

    def test_restart_preserves_tombstone_and_never_replays_nav(self):
        self.dispatch()
        restart = FullEngine(self.config, self.journal, self.transport, self.ros, self.authority,
            clock=lambda: self.clock.wall, monotonic=lambda: self.clock.mono)
        restart.tick()
        self.assertEqual(len(self.ros.requests), 1)
        self.assertEqual(self.journal.get(1)['state'], 'RESULT')

    def test_invalid_commands_never_ack_or_dispatch(self):
        for value in (dict(self.cmd, input=dict(self.cmd['input'], max_speed=1)), dict(self.cmd, action='PATROL'),
                      dict(self.cmd, stepType='EXECUTE_ACTION', action='CAPTURE_MEDIA', input={'mode': 'SNAPSHOT'})):
            with self.assertRaises(Rejected):
                self.receive(value)
        self.assertFalse(self.transport.publications)
        self.assertFalse(self.ros.requests)


class ExecutionTests(unittest.TestCase):
    def test_only_one_worker_and_cancel_latches_before_adapter_returns(self):
        entered, release = threading.Event(), threading.Event()
        def move(**_kwargs):
            entered.set()
            release.wait(1)
            return SimpleNamespace(success=True)
        adapter = SimpleNamespace(move_to_point=move, cancel_current_goal=Mock(), close=Mock())
        execution = NavigationExecution(adapter)
        execution.start({})
        self.assertTrue(entered.wait(1))
        with self.assertRaises(RuntimeError):
            execution.start({})
        execution.cancel()
        self.assertTrue(execution.faulted)
        release.set()
        execution.thread.join(1)
        self.assertTrue(execution.poll()[0])
        with self.assertRaises(RuntimeError):
            execution.start({})

    def test_adapter_error_latches_execution(self):
        execution = NavigationExecution(SimpleNamespace(move_to_point=Mock(side_effect=ValueError())))
        execution.start({})
        execution.thread.join(1)
        self.assertEqual(execution.poll(), (True, None))
        self.assertTrue(execution.faulted)

    def test_fault_clears_only_once_the_worker_has_ended(self):
        entered, release = threading.Event(), threading.Event()
        def move(**_kwargs):
            entered.set()
            release.wait(1)
            return SimpleNamespace(success=False)
        execution = NavigationExecution(SimpleNamespace(move_to_point=move, cancel_current_goal=Mock(), close=Mock()))
        execution.start({})
        self.assertTrue(entered.wait(1))
        execution.cancel()
        self.assertFalse(execution.clear_fault(), 'a running goal worker keeps the latch')
        release.set()
        execution.thread.join(1)
        execution.poll()
        self.assertTrue(execution.clear_fault())
        execution.start({})  # usable again for the next Mission
        execution.thread.join(1)


class ProfileTests(GatewayCase):
    def test_examples_disabled_and_config_inspection_is_offline(self):
        path = ROOT / 'ops/mqtt/gateway.full.json.example'
        self.assertFalse(Config.load(path).enabled)
        with patch('robot_mqtt_gateway.full_runtime.run', side_effect=AssertionError('live forbidden')), \
                contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(main(['--config', str(path), '--check-config']), 0)

    def test_duplicate_full_owner_rejected(self):
        path = str(self.directory / 'owner.lock')
        with owner_lock(path):
            with self.assertRaises(Rejected), owner_lock(path):
                pass

    def test_full_navigation_needs_no_expiring_review_file(self):
        example = json.loads((ROOT / 'ops/mqtt/gateway.full.json.example').read_bytes())
        self.assertNotIn('authority_review_file', example)
        config = replace(self.config, profile='full_navigation', authority_review_file=None)
        self.assertTrue(FullAuthority(config).load().permits())
        # A leftover Pi review file is never read, so even an expired one cannot block FULL.
        stale = self.directory / 'authority-full-review.json'
        stale.write_text(json.dumps(dict(valid_until='2000-01-01T00:00:00Z')))
        stale.chmod(0o600)
        kept = replace(config, authority_review_file=str(stale))
        self.assertTrue(FullAuthority(kept).load().permits())
        # The real gates stay: a disabled deployment and the wait-only profile are still refused.
        for refused, code in ((replace(config, enabled=False), 'STAGING_DISABLED'),
                              (self.config, 'FULL_NAVIGATION_PROFILE_REQUIRED')):
            with self.subTest(code=code), self.assertRaisesRegex(Rejected, code):
                FullAuthority(refused).load()
        self.assertFalse(FullAuthority(replace(config, enabled=False)).permits())

    def test_full_profile_cannot_run_via_wait_entrypoint(self):
        from robot_mqtt_gateway.__main__ import main as wait_main
        with contextlib.redirect_stderr(io.StringIO()):
            self.assertEqual(wait_main(['--config', str(ROOT / 'ops/mqtt/gateway.full.json.example'),
                                       '--run-wait-only-staging']), 2)
