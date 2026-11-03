"""Explicit FULL entrypoint. --help/--check-config import no ROS or devices."""

import argparse
from contextlib import contextmanager
import fcntl
import os
import signal
import stat
import sys

from robot_mqtt_gateway.config import Authority, Config
from robot_mqtt_gateway.protocol import Rejected


@contextmanager
def owner_lock(path='/tmp/hsmibot-mqtt-full-owner.lock'):
    fd = os.open(path, os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW | os.O_NONBLOCK, 0o600)
    try:
        info = os.fstat(fd)
        if not stat.S_ISREG(info.st_mode) or info.st_uid != os.getuid() or info.st_mode & 0o077:
            raise Rejected('UNSAFE_FULL_OWNER_LOCK')
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise Rejected('FULL_OWNER_ALREADY_RUNNING') from None
        yield
    finally:
        os.close(fd)


def run(config, authority):
    # Local imports are intentional: configuration checks cannot initialize ROS.
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String
    from geometry_msgs.msg import Twist
    from robot_agent.full_navigation import create_nav2_adapter
    from robot_mqtt_gateway.full_engine import FullEngine
    from robot_mqtt_gateway.full_ros import FullRos
    from robot_mqtt_gateway.journal import Journal
    from robot_mqtt_gateway.full_transport import FullMqttTransport
    from robot_mqtt_gateway.config_sync import RuntimeConfiguration, UnconfiguredRuntime, Settings, BackendClient, SyncCoordinator

    def terminate(_signum, _frame):
        raise KeyboardInterrupt
    previous = signal.signal(signal.SIGTERM, terminate)
    journal = transport = node = adapter = ros = engine = sync = None
    try:
        journal = Journal(config)  # Same namespace/journal as C8; prevents ID replay.
        from robot_mqtt_gateway.sim_runtime import maybe_loopback, maybe_seed_snapshot
        transport = maybe_loopback(config) or FullMqttTransport(config)
        rclpy.init(args=[])
        signal.signal(signal.SIGTERM, terminate)
        from robot_mqtt_gateway.full_ros import execution_mode
        from rclpy.parameter import Parameter
        overrides = []
        if execution_mode() == 'simulation':
            overrides = [Parameter('use_sim_time', Parameter.Type.BOOL, True)]
        node = Node('robot_mqtt_gateway_full', enable_rosout=False, start_parameter_services=False,
                    parameter_overrides=overrides)
        adapter = create_nav2_adapter()
        try:
            configuration = RuntimeConfiguration(config.state_dir)
        except Exception:
            configuration = UnconfiguredRuntime()
            print('CONFIG_SYNC_STORAGE_UNAVAILABLE; navigation blocked', flush=True)
        else:
            try:
                maybe_seed_snapshot(configuration)
            except Exception as exc:
                print('SIM_CONFIG_SEED_FAILED: %s' % exc, flush=True)
        ros = FullRos(node, String, adapter, configuration=configuration)
        engine = FullEngine(config, journal, transport, ros, authority)
        if isinstance(configuration, RuntimeConfiguration):
            try:
                settings = Settings.from_env()
                client = None if settings is None else BackendClient(settings)
            except Exception:
                client = None
                print('CONFIG_SYNC_SETTINGS_INVALID; manual sync unavailable', flush=True)
            sync = SyncCoordinator(configuration, client, lambda: ros.active is None and ros.idle(), transport)
        teleop_pub = node.create_publisher(Twist, '/controller/cmd_vel', 1)
        last_teleop_time = 0.0
        teleop_active = False

        def tick():
            nonlocal last_teleop_time, teleop_active
            engine.tick()
            if sync is not None:
                sync.tick()
            item = transport.pop_teleop() if hasattr(transport, 'pop_teleop') else None
            now = time.monotonic()
            if item is not None:
                lx, az, _ = item
                if ros.active is None:
                    twist = Twist()
                    twist.linear.x = float(lx)
                    twist.angular.z = float(az)
                    teleop_pub.publish(twist)
                    last_teleop_time = now
                    teleop_active = (lx != 0.0 or az != 0.0)
            elif teleop_active and (now - last_teleop_time > 0.5):
                twist = Twist()
                twist.linear.x = 0.0
                twist.angular.z = 0.0
                teleop_pub.publish(twist)
                teleop_active = False
        node.create_timer(0.05, tick)
        def report():
            print('FULL_NAVIGATION graph_ready=%s mqtt_ready=%s active=%s faulted=%s localization_ready=%s config_version=%s config_sync_error=%s' %
                  (ros.graph_ready(), transport.ready, ros.active is not None, ros.faulted,
                   ros.localization.ready(), configuration.applied_version, (None if sync is None else sync.last_error) or getattr(configuration, 'startup_error', None)), flush=True)
        node.create_timer(2.0, report)
        transport.start()
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        # Attempt all teardown; revoke authority before action cancellation/network.
        failure = None
        callbacks = []
        if engine is not None:
            callbacks.append(engine.close)
        if sync is not None:
            callbacks.append(sync.close)
        if ros is not None:
            callbacks.append(ros.close)
        elif adapter is not None:
            callbacks.append(adapter.close)
        if transport is not None:
            callbacks.append(transport.close)
        if node is not None:
            callbacks.append(node.destroy_node)
        callbacks.append(lambda: rclpy.shutdown() if rclpy.ok() else None)
        if journal is not None:
            callbacks.append(journal.close)
        callbacks.append(lambda: signal.signal(signal.SIGTERM, previous))
        for callback in callbacks:
            try:
                callback()
            except BaseException as exc:
                failure = failure or exc
        if failure is not None:
            raise failure


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', required=True)
    action = parser.add_mutually_exclusive_group(required=True)
    action.add_argument('--check-config', action='store_true')
    action.add_argument('--run-full-navigation', action='store_true')
    args = parser.parse_args(argv)
    try:
        config = Config.load(args.config)
        if config.profile != 'full_navigation':
            raise Rejected('FULL_NAVIGATION_PROFILE_REQUIRED')
        if args.check_config:
            print('FULL_CONFIG_SHAPE_VALID; LIVE_NAVIGATION_UNVERIFIED')
            return 0
        authority = Authority(config).load()
        os.umask(0o077)
        with owner_lock():
            run(config, authority)
        return 0
    except KeyboardInterrupt:
        return 0
    except Rejected as exc:
        print('FULL_NAVIGATION_BLOCKED: ' + exc.args[0], file=sys.stderr)
        return 2


if __name__ == '__main__':
    sys.exit(main())
