"""Explicit controlled staging entrypoint. Imports and --help never start services."""

import argparse
import json
import os
import signal
import sys
import traceback

from robot_mqtt_gateway.config import Authority, Config
from robot_mqtt_gateway.protocol import Rejected


def run(config, authority, observation_dir=None):
    # Keep ROS imports out of offline configuration/metadata inspection.
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String

    from robot_mqtt_gateway.engine import Engine
    from robot_mqtt_gateway.journal import Journal
    from robot_mqtt_gateway.mqtt_transport import MqttTransport
    from robot_mqtt_gateway.ros_bridge import RosBridge
    from robot_mqtt_gateway.observation import Snapshot

    os.umask(0o077)
    journal = transport = engine = node = snapshot = None
    previous_term = signal.getsignal(signal.SIGTERM)
    def terminate(_signum, _frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, terminate)
    try:
        # Lock and durable recovery precede all connections/publications.
        journal = Journal(config)
        if observation_dir is not None:
            snapshot = Snapshot(observation_dir)
            snapshot.write(lifecycle='starting', expected_command_ids=config.expected_command_ids)
        transport = MqttTransport(config)
        rclpy.init(args=[])
        # rclpy may install its own SIGTERM handler during init. Keep teardown
        # under this process's finally block and leave the context alive until
        # ingress has been fenced and the owned resources are closed.
        signal.signal(signal.SIGTERM, terminate)
        node = Node('robot_mqtt_gateway', enable_rosout=False, start_parameter_services=False)
        bridge = RosBridge(node, String)
        engine = Engine(config, journal, transport, bridge, authority)
        def on_result(msg):
            actual = engine.ros_result(msg.data)
            if actual is not None:
                # Evidence from the existing subscriber, no extra DDS participant
                # or raw external error logging. Full bounded error is in journal.
                print(json.dumps(dict(event='ROS_WAIT_RESULT_ACCEPTED',
                    workflow_id=actual['workflow_id'], step_id=actual['step_id'],
                    status=actual['status'],
                    output=actual['output'] if actual['status'] == 'SUCCEEDED' else None),
                    sort_keys=True), flush=True)
        node.create_subscription(String, '/robot_agent/step_result', on_result, 10)
        node.create_timer(0.05, engine.tick)
        def report():
            fields = dict(mqtt_connected=transport.ready,
                ros_wait_graph_ready=bridge.ready(), mqtt_epoch=transport.epoch,
                expected_command_ids=config.expected_command_ids,
                diagnostics=dict(engine.diagnostics), full_ready=False, minimal_ready=False,
                lifecycle='running', authority_valid=authority.permits(),
                clock_consistent=engine.clock_consistent())
            if snapshot is not None:
                snapshot.write(**fields)
            print(json.dumps(fields, sort_keys=True), flush=True)
        node.create_timer(5.0, report)
        transport.start()
        # Our Python TERM handler replaces ROS's wakeup handler. Bound the DDS
        # wait so idle shutdown can reach the finally block.
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        # Attempt every cleanup and preserve the original execution failure.
        # SIGTERM/KeyboardInterrupt is a normal stop, so cleanup failures still
        # make that stop unsuccessful. Durable intent is never changed here.
        original = sys.exc_info()[1]
        if original is not None and not isinstance(original, KeyboardInterrupt):
            traceback.print_exception(type(original), original, original.__traceback__, file=sys.stderr)
            sys.stderr.flush()  # Preserve the cause even if teardown blocks.
        failure = None
        callbacks = []
        if snapshot is not None:
            callbacks.append(lambda: snapshot.write(lifecycle='stopping',
                expected_command_ids=config.expected_command_ids))
        callbacks.extend(resource.close for resource in (engine, transport) if resource is not None)
        if node is not None:
            callbacks.append(node.destroy_node)
        callbacks.append(lambda: rclpy.shutdown() if rclpy.ok() else None)
        if journal is not None:
            callbacks.append(journal.close)
        callbacks.append(lambda: signal.signal(signal.SIGTERM, previous_term))
        for callback in callbacks:
            try:
                callback()
            except BaseException as exc:
                failure = failure or exc
        if failure is not None:
            print('MQTT_GATEWAY_CLEANUP_FAILED; review owned exit and journal', file=sys.stderr)
            if original is None or isinstance(original, KeyboardInterrupt):
                raise failure


def main(argv=None):
    parser = argparse.ArgumentParser(description='Explicit MQTT v2 WAIT-only staging; never FULL/MINIMAL bringup.')
    parser.add_argument('--config', required=True)
    parser.add_argument('--observation-dir', help='New private transient directory for owned C8 readiness snapshots')
    selection = parser.add_mutually_exclusive_group(required=True)
    selection.add_argument('--check-config', action='store_true', help='Offline shape check only; no credentials, journal or runtime opened')
    selection.add_argument('--run-wait-only-staging', action='store_true', help='Explicitly start the configured network/ROS bridge')
    selection.add_argument('--run-c8-wait-only', action='store_true', help='Single Backend-owned ID tuple required; same MQTT v2 contract')
    args = parser.parse_args(argv)
    try:
        config = Config.load(args.config)
        if config.profile != 'wait_only':
            raise Rejected('WAIT_ONLY_PROFILE_REQUIRED')
        if args.check_config:
            print('CONFIG_SHAPE_VALID; AUTHORITY_AND_LIVE_E2E_UNVERIFIED; FULL_READY=false; MINIMAL_READY=false')
            return 0
        if args.run_c8_wait_only and config.expected_command_ids is None:
            raise Rejected('C8_COMMAND_IDS_REQUIRED')
        authority = Authority(config).load()
        if args.observation_dir is None:
            run(config, authority)
        else:
            run(config, authority, args.observation_dir)
        return 0
    except KeyboardInterrupt:
        return 0
    except Rejected as exc:
        print('MQTT_GATEWAY_BLOCKED: ' + exc.args[0], file=sys.stderr)
        return 2
    except Exception:
        traceback.print_exc(file=sys.stderr)
        print('MQTT_GATEWAY_BLOCKED: RUNTIME_OR_PERSISTENCE_FAILURE; review journal; no automatic replay', file=sys.stderr)
        return 70


if __name__ == '__main__':
    sys.exit(main())
