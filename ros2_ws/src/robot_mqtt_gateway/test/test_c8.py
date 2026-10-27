"""C8 real source pipeline, injected ROS/MQTT/clocks; no runtime is launched."""

import importlib.util
from dataclasses import asdict, replace
import io
import json
import signal
import sys
from types import SimpleNamespace
from unittest import mock
import xml.etree.ElementTree as ET

import yaml

from helpers import ROOT, GatewayCase, canonical, command, result_ack
from robot_mqtt_gateway.protocol import Rejected, validate


def load_source(name, path):
    spec = importlib.util.spec_from_file_location(name, ROOT / path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class C8Tests(GatewayCase):
    def test_owned_agent_status_rejects_pid_reuse_and_unrelated_process(self):
        owner = load_source('c8_owner_fixture', 'ops/mqtt/c8_agent_owner.py')
        proc = self.directory / 'proc'
        process = proc / '123'
        process.mkdir(parents=True)
        (process / 'stat').write_text('123 (python worker) ' + ' '.join(['0'] * 19 + ['456']))
        (process / 'cmdline').write_bytes(b'python3\0-c\0from robot_agent.wait_only_test_node import main; main()')
        lock = self.directory / 'agent.lock'
        lock.write_text(json.dumps(dict(pid=123, start='456')))
        lock.chmod(0o600)
        self.assertEqual(owner.owned_pid(lock, proc), 123)
        lock.write_text(json.dumps(dict(pid=123, start='789')))
        with self.assertRaisesRegex(ValueError, 'STALE_OR_UNRELATED_OWNER'):
            owner.owned_pid(lock, proc)
        lock.write_text(json.dumps(dict(pid=123, start='456')))
        (process / 'cmdline').write_bytes(b'python3 unrelated.py')
        with self.assertRaises(ValueError):
            owner.owned_pid(lock, proc)

    def test_agent_down_signals_only_verified_pidfd_and_status_never_signals(self):
        owner = load_source('c8_owner_stop_fixture', 'ops/mqtt/c8_agent_owner.py')
        with mock.patch.object(owner, 'owned_pid', return_value=123), \
                mock.patch.object(owner, 'identity', return_value=(123, '456')), \
                mock.patch.object(owner.os, 'pidfd_open', return_value=99) as pidfd, \
                mock.patch.object(owner.select, 'poll') as poll, \
                mock.patch.object(owner.signal, 'pidfd_send_signal') as send, \
                mock.patch.object(owner.os, 'close') as close, \
                mock.patch('sys.stdout', new=io.StringIO()):
            self.assertEqual(owner.main(['status']), 0)
            pidfd.assert_not_called()
            send.assert_not_called()
            poll.return_value.poll.return_value = [(99, owner.select.POLLIN)]
            self.assertEqual(owner.main(['down', '--pid', '123', '--start', '456']), 0)
            send.assert_called_once_with(99, signal.SIGTERM)
            close.assert_called_once_with(99)

    def test_c8_scope_rejects_queued_c7_command_before_receipt_or_ros(self):
        self.engine.config = replace(self.config, expected_command_ids=[4, 5, 6])
        with self.assertRaisesRegex(Rejected, 'COMMAND_OUTSIDE_C8_SCOPE'):
            self.receive()
        self.assertEqual(self.transport.publications, [])
        self.assertIsNone(self.journal.get(1))
        self.receive(command(self.clock, commandId=4, workflowRunId=5, stepRunId=6))
        self.engine.tick()
        self.assertEqual(len(self.ros.requests), 1)

    def test_c8_cli_requires_backend_ids_before_opening_authority_or_runtime(self):
        from robot_mqtt_gateway.__main__ import main
        cfg = self.directory / 'config.json'
        cfg.write_text(json.dumps(asdict(self.config)))
        with mock.patch('robot_mqtt_gateway.__main__.run') as run, \
                mock.patch('robot_mqtt_gateway.__main__.Authority') as authority, \
                mock.patch('sys.stderr', new=io.StringIO()):
            self.assertEqual(main(['--config', str(cfg), '--run-c8-wait-only']), 2)
        run.assert_not_called()
        authority.assert_not_called()
        for ids in ([], [1, 2], [True, 2, 3], [0, 2, 3], [1.0, 2, 3], ['1', 2, 3]):
            with self.subTest(ids=ids), self.assertRaises(Rejected):
                replace(self.config, expected_command_ids=ids)

    def test_agent_startup_constructs_no_hardware_and_emits_no_initial_commands(self):
        fixture = load_source('c8_import_fixture', 'ros2_ws/src/robot_agent/test/test_isolated_wait_agent.py')
        with mock.patch('socket.socket', side_effect=AssertionError('network forbidden')), \
                mock.patch('subprocess.Popen', side_effect=AssertionError('process forbidden')), \
                mock.patch('os.open', side_effect=AssertionError('device access forbidden')), \
                fixture.fake_ros_agent() as (target, _):
            agent = target.WaitOnlyTestAgentNode()
            self.assertEqual(agent.timers, [])
            self.assertTrue(all(messages == [] for messages in agent.publications.values()))
            self.assertEqual(set(agent._dispatcher._registry.supported_step_types()), {'CONDITION'})
            self.assertNotIn('robot_agent.agent_node', sys.modules)
            agent.close()

    def test_actual_wait_pipeline_full_ack_lifecycle_and_lossless_id_mapping(self):
        fixture = load_source('c8_agent_fixture', 'ros2_ws/src/robot_agent/test/test_isolated_wait_agent.py')
        with fixture.fake_ros_agent() as (target, _):
            agent = target.WaitOnlyTestAgentNode()
            self.addCleanup(agent.close)
            agent._dispatcher._registry.get('CONDITION')._sleep = self.clock.advance
            self.cmd = command(self.clock, commandId=9223372036854775807,
                               workflowRunId=9007199254740993, stepRunId=9007199254740995)
            def dispatch(request):
                self.ros.requests.append(request)
                agent._request_callback(SimpleNamespace(data=canonical(request)))
            self.ros.dispatch = dispatch
            self.receive()
            self.receive()  # Duplicate receipt is re-ACKed before execution.
            self.engine.tick()
            row = self.journal.get(self.cmd['commandId'])
            self.assertEqual(self.ros.requests[0]['workflow_id'], row['ros_workflow'])
            self.assertEqual(self.ros.requests[0]['step_id'], row['ros_step'])
            self.assertEqual(len(agent._worker.pending), 1)
            self.assertEqual(self.published('STEP_RESULT'), [])
            agent._worker.run_next()
            actual = agent.publications['/robot_agent/step_result'][0]
            self.assertEqual(self.engine.ros_result(canonical(actual)), actual)
            self.engine.tick()
            result = self.published('STEP_RESULT')[-1]
            validate(result, 'STEP_RESULT')
            for kind in ('COMMAND_ACK', 'STEP_RESULT'):
                for message in self.published(kind):
                    for key in ('commandId', 'workflowRunId', 'stepRunId'):
                        self.assertEqual(message[key], self.cmd[key])
            self.assertEqual(result['status'], 'SUCCEEDED')
            self.receive(result_ack(self.cmd), kind='RESULT_ACK')
            self.assertEqual(self.journal.get(self.cmd['commandId'])['state'], 'ACKED')
            self.engine.ros_result(canonical(actual))
            self.receive()
            self.engine.tick()
            self.assertEqual(len(self.ros.requests), 1)
            self.assertEqual(agent._worker.pending, [])

    def test_every_non_c8_command_is_rejected_before_ros_or_application_ack(self):
        for change in (dict(stepType='NAVIGATE', action='MOVE_TO_POINT'),
                       dict(stepType='EXECUTE_ACTION', action='CAPTURE_MEDIA'),
                       dict(action='CHECK_IF'), dict(input={'duration_seconds': 2}),
                       dict(input={'duration_seconds': True}), dict(input={'duration_seconds': 1.0}),
                       dict(input={'duration_seconds': 1, 'motor': True}), dict(extra=True)):
            with self.subTest(change=change), self.assertRaises(Rejected):
                self.receive(dict(self.cmd, **change))
        self.engine.tick()
        self.assertEqual(self.ros.requests, [])
        self.assertEqual(self.transport.publications, [])

    def test_disconnect_and_fast_reconnect_fences_accepted_work(self):
        self.receive()
        self.transport.epoch += 2  # Reconnected between executor ticks.
        self.engine.tick()
        self.assertEqual(self.ros.requests, [])
        self.assertEqual(self.published('STEP_RESULT')[-1]['error'], 'MQTT_DELIVERY_UNCERTAIN')

    def test_reconnect_during_intent_commit_cannot_dispatch(self):
        self.receive()
        mark = self.journal.mark_dispatch
        def reconnect(ident):
            mark(ident)
            self.transport.epoch += 2
        with mock.patch.object(self.journal, 'mark_dispatch', side_effect=reconnect):
            self.engine.tick()
        self.assertEqual(self.ros.requests, [])
        self.assertEqual(self.published('STEP_RESULT')[-1]['error'], 'DISPATCH_FENCED_AFTER_DURABLE_INTENT')

    def test_failed_command_ack_publication_never_dispatches(self):
        with mock.patch.object(self.transport, 'publish', return_value=False):
            self.receive()
        self.engine.tick()
        self.assertEqual(self.ros.requests, [])
        self.assertEqual(self.published('STEP_RESULT')[-1]['error'], 'COMMAND_ACK_DELIVERY_UNCERTAIN')

    def test_disconnect_then_late_ros_success_cannot_overwrite_failure(self):
        self.dispatch()
        self.transport.ready = False
        self.transport.epoch += 1
        self.clock.advance(1)
        self.engine.ros_result(canonical(self.success()))
        self.transport.ready = True
        self.engine.tick()
        self.assertEqual(self.published('STEP_RESULT')[-1]['status'], 'FAILED')
        self.assertEqual(len(self.ros.requests), 1)

    def test_actual_agent_failure_error_is_preserved_with_schema_bound(self):
        self.dispatch()
        error = 'WAIT failed: ' + '\u03bb' * 300
        self.engine.ros_result(canonical(dict(self.success(), status='FAILED', output={}, error=error)))
        result = json.loads(self.journal.get(1)['result'])
        validate(result, 'STEP_RESULT')
        self.assertEqual(result['error'], error[:256])
        self.assertIsNone(result['output'])

    def test_closed_gateway_ignores_results_and_rejects_ingress(self):
        self.dispatch()
        self.clock.advance(1)
        self.engine.close()
        self.engine.ros_result(canonical(self.success()))
        with self.assertRaisesRegex(Rejected, 'GATEWAY_CLOSED'):
            self.receive()
        self.assertIsNone(self.journal.get(1)['result'])

    def test_agent_duplicate_lock_precedes_ros_init_and_sigterm_closes_worker(self):
        fixture = load_source('c8_shutdown_fixture', 'ros2_ws/src/robot_agent/test/test_isolated_wait_agent.py')
        with fixture.fake_ros_agent() as (target, ros):
            with target.instance_lock():
                with self.assertRaises(BlockingIOError):
                    target.main()
            ros.init.assert_not_called()
            previous = signal.getsignal(signal.SIGTERM)
            ros.init.side_effect = lambda **_: signal.signal(signal.SIGTERM, signal.SIG_DFL)
            def stop(node, timeout_sec):
                self.assertEqual(timeout_sec, 0.1)
                signal.getsignal(signal.SIGTERM)(signal.SIGTERM, None)
            ros.spin_once.side_effect = stop
            with mock.patch.object(target.WaitOnlyTestAgentNode, 'close') as close:
                target.main()
            close.assert_called_once()
            ros.shutdown.assert_called_once()
            self.assertIs(signal.getsignal(signal.SIGTERM), previous)

    def test_gateway_sigterm_cleans_every_resource_even_if_transport_close_fails(self):
        fixture = load_source('c8_gateway_fixture', 'ros2_ws/src/robot_agent/test/test_isolated_wait_agent.py')
        with fixture.fake_ros_agent() as (_, ros):
            from robot_mqtt_gateway.__main__ import run
            events = []
            journal, transport, engine, node = (mock.Mock() for _ in range(4))
            journal.close.side_effect = lambda: events.append('journal')
            def close_transport():
                events.append('transport')
                raise RuntimeError('injected cleanup failure')
            transport.close.side_effect = close_transport
            engine.close.side_effect = lambda: events.append('engine')
            node.destroy_node.side_effect = lambda: events.append('node')
            ros.shutdown.side_effect = lambda: events.append('ros')
            engine.ros_result.return_value = dict(workflow_id='w', step_id='s', status='FAILED',
                                                 output={'private': 'not-for-logs'}, error='private-error')
            def report_then_stop(_, timeout_sec):
                self.assertEqual(timeout_sec, 0.1)
                node.create_subscription.call_args.args[2](SimpleNamespace(data='injected-result'))
                signal.getsignal(signal.SIGTERM)(signal.SIGTERM, None)
            ros.spin_once.side_effect = report_then_stop
            ros.init.side_effect = lambda **_: signal.signal(signal.SIGTERM, signal.SIG_DFL)
            previous = signal.getsignal(signal.SIGTERM)
            # Dummy transport module prevents importing Paho in this lifecycle test.
            fake_transport = SimpleNamespace(MqttTransport=mock.Mock(return_value=transport))
            with mock.patch.dict(sys.modules, {'robot_mqtt_gateway.mqtt_transport': fake_transport}), \
                    mock.patch('rclpy.node.Node', return_value=node), \
                    mock.patch('robot_mqtt_gateway.journal.Journal', return_value=journal), \
                    mock.patch('robot_mqtt_gateway.engine.Engine', return_value=engine), \
                    mock.patch('robot_mqtt_gateway.ros_bridge.RosBridge'), \
                    mock.patch('sys.stdout', new=io.StringIO()) as output:
                with self.assertRaisesRegex(RuntimeError, 'injected cleanup failure'):
                    run(self.config, self.authority)
            self.assertEqual(json.loads(output.getvalue()), dict(event='ROS_WAIT_RESULT_ACCEPTED',
                workflow_id='w', step_id='s', status='FAILED', output=None))
            self.assertEqual(events, ['engine', 'transport', 'node', 'ros', 'journal'])
            self.assertIs(signal.getsignal(signal.SIGTERM), previous)

    def test_c8_profile_keeps_ros_host_network_and_hardware_out_of_gateway(self):
        compose = yaml.safe_load((ROOT / 'ops/mqtt/compose.c8.yaml').read_text())
        self.assertEqual(set(compose['services']), {'robot-mqtt-gateway'})
        service = compose['services']['robot-mqtt-gateway']
        self.assertEqual(service['network_mode'], 'host')
        self.assertEqual(service['restart'], 'no')
        self.assertNotIn('networks', compose)
        self.assertNotIn('devices', service)
        self.assertNotIn('privileged', service)
        self.assertTrue(all('HSMIBOT_C8_' in item['source'] for item in service['volumes']))
        xml = ET.parse(ROOT / 'ops/mqtt/cyclonedds.c8.xml')
        ns = {'c': 'https://cdds.io/config'}
        self.assertEqual(xml.find('.//c:NetworkInterfaceAddress', ns).text, '127.0.0.1')
        self.assertEqual(xml.find('.//c:AllowMulticast', ns).text, 'false')
        self.assertEqual([item.attrib['Address'] for item in xml.findall('.//c:Peer', ns)], ['127.0.0.1'])

    def test_metadata_preflight_rejects_stopped_broker_and_duplicate_owners(self):
        preflight = load_source('c8_preflight_fixture', 'ops/mqtt/c8_preflight.py')
        rows = [dict(name=preflight.ROS, status='exited', network='host', health='none'),
                dict(name=preflight.BROKER, status='exited', network='bridge', health='none')]
        self.assertIn('BROKER_NOT_HEALTHY', preflight.assess(rows))
        rows[0]['network'] = 'bridge'
        rows.append(dict(name='other-mqtt-gateway', status='running', network='host', health='none'))
        self.assertIn('ROS_HOST_NETWORK_REQUIRED', preflight.assess(rows))
        self.assertIn('EXISTING_ROBOT_OR_GATEWAY_OWNER', preflight.assess(rows))
