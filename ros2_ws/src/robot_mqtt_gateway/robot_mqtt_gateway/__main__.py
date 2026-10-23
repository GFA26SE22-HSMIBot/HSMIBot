"""Explicit controlled staging entrypoint. Imports and --help never start services."""

import argparse
from contextlib import ExitStack
import json
import os
import sys

from robot_mqtt_gateway.config import Authority, Config
from robot_mqtt_gateway.protocol import Rejected


def run(config, authority):
    # Keep ROS imports out of offline configuration/metadata inspection.
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String

    from robot_mqtt_gateway.engine import Engine
    from robot_mqtt_gateway.journal import Journal
    from robot_mqtt_gateway.mqtt_transport import MqttTransport
    from robot_mqtt_gateway.ros_bridge import RosBridge

    os.umask(0o077)
    journal = transport = engine = node = None
    try:
        # Lock and durable recovery precede all connections/publications.
        journal = Journal(config)
        transport = MqttTransport(config)
        rclpy.init(args=[])
        node = Node('robot_mqtt_gateway', enable_rosout=False, start_parameter_services=False)
        bridge = RosBridge(node, String)
        engine = Engine(config, journal, transport, bridge, authority)
        node.create_subscription(String, '/robot_agent/step_result', lambda msg: engine.ros_result(msg.data), 10)
        node.create_timer(0.05, engine.tick)
        def report():
            print(json.dumps(dict(mqtt_connected=transport.ready,
                diagnostics=dict(engine.diagnostics), full_ready=False, minimal_ready=False),
                sort_keys=True), flush=True)
        node.create_timer(5.0, report)
        transport.start()
        rclpy.spin(node)
    finally:
        # ExitStack runs every cleanup even if another cleanup fails. No new
        # dispatch or fabricated result during teardown; durable intent survives.
        with ExitStack() as cleanup:
            if journal is not None:
                cleanup.callback(journal.close)
            cleanup.callback(lambda: rclpy.shutdown() if rclpy.ok() else None)
            if node is not None:
                cleanup.callback(node.destroy_node)
            if transport is not None:
                cleanup.callback(transport.close)
            if engine is not None:
                cleanup.callback(engine.close)


def main(argv=None):
    parser = argparse.ArgumentParser(description='Explicit MQTT v1 WAIT-only staging; never FULL/MINIMAL bringup.')
    parser.add_argument('--config', required=True)
    selection = parser.add_mutually_exclusive_group(required=True)
    selection.add_argument('--check-config', action='store_true', help='Offline shape check only; no credentials, journal or runtime opened')
    selection.add_argument('--run-wait-only-staging', action='store_true', help='Explicitly start the configured network/ROS bridge')
    args = parser.parse_args(argv)
    try:
        config = Config.load(args.config)
        if args.check_config:
            print('CONFIG_SHAPE_VALID; AUTHORITY_AND_LIVE_E2E_UNVERIFIED; FULL_READY=false; MINIMAL_READY=false')
            return 0
        authority = Authority(config).load()
        run(config, authority)
        return 0
    except KeyboardInterrupt:
        return 0
    except Rejected as exc:
        print('MQTT_GATEWAY_BLOCKED: ' + exc.args[0], file=sys.stderr)
        return 2
    except Exception:
        print('MQTT_GATEWAY_BLOCKED: RUNTIME_OR_PERSISTENCE_FAILURE; review journal; no automatic replay', file=sys.stderr)
        return 70


if __name__ == '__main__':
    sys.exit(main())
