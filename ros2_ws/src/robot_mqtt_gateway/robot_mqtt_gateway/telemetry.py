"""Robot -> Backend telemetry over a separate, write-only MQTT principal.

Independent of the command Gateway: no subscriptions, journal, motion lease or
execution authority. QoS 0, retain false, 5-second MQTT 5 message expiry.
--help/--check-config import no ROS and open no sockets.
"""

import argparse
from dataclasses import dataclass
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import re
import signal
import ssl
import sys
import time
import uuid

from robot_mqtt_gateway.config import private_file
from robot_mqtt_gateway.full_protocol import TELEOP_MAX_ANGULAR_SPEED, max_linear_speed, topics
from robot_mqtt_gateway.host_metrics import HostMetrics
from robot_mqtt_gateway.mapping import telemetry_mode
from robot_mqtt_gateway.protocol import Rejected, canonical, decode

POSE_FRESH_SECONDS = 5.0
BATTERY_FRESH_SECONDS = 30.0
NAVIGATION_FRESH_SECONDS = 1.0
# Nav2 replans about once per second while a goal is active; an older plan is a finished or abandoned goal.
PLAN_FRESH_SECONDS = 3.0
ENVIRONMENT_FRESH_SECONDS = 5.0
BATTERY_EMA_ALPHA = 0.03
BATTERY_PUBLISH_QUANTUM_MV = 100
# The Gateway publishes its localization status every second; LocalizationGuard.MAX_AGE is 3 s.
LOCALIZATION_FRESH_SECONDS = 3.0
LOCALIZATION_STATUS = {
    'START_POSE_CONFIGURED': 'CONFIGURED', 'START_POSE_UNCONFIGURED': 'UNCONFIGURED', 'START_POSE_INVALID': 'INVALID',
}
SIGMA_MAX = 100.0
PLAN_MAX_POINTS = 32
PLAN_MIN_SPACING_M = 0.05
MESSAGE_EXPIRY_SECONDS = 5
COMMAND_PRINCIPALS = ('hsmibot-robot', 'hsmibot-backend-active')
ROS_TOPIC = re.compile(r'(/[A-Za-z][A-Za-z0-9_]*)+')
TF_FRAME = re.compile(r'[A-Za-z][A-Za-z0-9_]{0,63}')
_GAS_CALIBRATION = {
    'READY', 'CALIBRATED', 'UNCALIBRATED', 'WARMING_UP', 'INVALID',
    'MISSING_HARDWARE_CONFIG', 'INVALID_ADC', 'OUT_OF_RANGE', 'BELOW_RANGE',
}
_GAS_MEASUREMENT = {'READY', 'BELOW_RANGE', 'OUT_OF_RANGE', 'UNAVAILABLE'}


def _validate_gas_estimate(raw):
    """Optional MQ ppm block: additive on TELEMETRY.environment; reject malformed values.

    In-band READY requires ppm. CALIBRATED+BELOW/OUT_OF_RANGE accepts
    an extrapolated display estimate or null when no estimate is available.
    ppm is forbidden for UNCALIBRATED / WARMING_UP / INVALID*.
    """
    if not isinstance(raw, dict):
        raise ValueError
    gas, status = raw.get('gas'), raw.get('calibrationStatus')
    if type(gas) is not str or not 1 <= len(gas) <= 32 or type(status) is not str or status not in _GAS_CALIBRATION:
        raise ValueError
    measurement = raw.get('measurementStatus')
    if measurement is not None and (type(measurement) is not str or measurement not in _GAS_MEASUREMENT):
        raise ValueError
    ppm = raw.get('ppm')
    if ppm is not None and (type(ppm) not in (int, float) or not math.isfinite(ppm) or ppm < 0 or ppm > 1_000_000):
        raise ValueError
    in_band = status == 'READY' or (status == 'CALIBRATED' and measurement in (None, 'READY'))
    extrapolated = status == 'CALIBRATED' and measurement in ('BELOW_RANGE', 'OUT_OF_RANGE')
    if (in_band and ppm is None) or (not in_band and not extrapolated and ppm is not None):
        raise ValueError
    out = dict(gas=gas, calibrationStatus=status, ppm=None if ppm is None else round(float(ppm), 1))
    if measurement is not None:
        out['measurementStatus'] = measurement
    for key, dest in (('rsOhm', 'rsOhm'), ('rsOverR0', 'rsOverR0')):
        item = raw.get(key)
        if item is None:
            continue
        if type(item) not in (int, float) or not math.isfinite(item) or item <= 0:
            raise ValueError
        out[dest] = round(float(item), 4 if dest == 'rsOverR0' else 1)
    return out


@dataclass(frozen=True)
class TelemetryConfig:
    enabled: bool
    broker_host: str
    broker_port: int
    ca_file: str
    username: str
    password_file: str
    client_id: str
    topic_prefix: str
    period_seconds: float = 1.0
    pose_topic: str = '/amcl_pose'
    battery_topic: str = '/ros_robot_controller/battery'
    navigation_status_topic: str = '/full/motor_status'
    plan_topic: str = '/plan'
    # Null disables the optional source and omits environment from MQTT entirely.
    environment_topic: str | None = '/environment/telemetry'
    # The Gateway LocalizationGuard status; null disables the optional source and omits localization.
    localization_topic: str | None = '/full/localization_status'
    # AMCL only publishes pose_topic after an update, so a stationary robot reads map -> base_frame from TF instead.
    base_frame: str = 'base_footprint'
    # Mapping Studio Mode Manager status (read-only mount); null disables. A missing file omits `mode`.
    mode_status_path: str | None = '/var/lib/hsmibot-mode/status.json'

    def __post_init__(self):
        if type(self.enabled) is not bool or type(self.broker_port) is not int or self.broker_port != 8883:
            raise Rejected('TLS_PORT_8883_REQUIRED')
        if not isinstance(self.broker_host, str) or not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9.:-]{0,252}', self.broker_host):
            raise Rejected('INVALID_BROKER_HOST')
        for value in (self.client_id, self.username):
            if not isinstance(value, str) or not re.fullmatch(r'[A-Za-z0-9_-]{1,100}', value):
                raise Rejected('INVALID_CLIENT_IDENTITY')
        # Telemetry must never share a command-capable credential or its broker session.
        if self.username in COMMAND_PRINCIPALS or self.client_id in COMMAND_PRINCIPALS:
            raise Rejected('TELEMETRY_PRINCIPAL_REQUIRED')
        for value in (self.ca_file, self.password_file):
            if not isinstance(value, str) or not Path(value).is_absolute() or '..' in Path(value).parts:
                raise Rejected('ABSOLUTE_PATH_REQUIRED')
        if type(self.period_seconds) not in (int, float) or not 0.5 <= self.period_seconds <= 10:
            raise Rejected('INVALID_TELEMETRY_PERIOD')
        for value in (self.pose_topic, self.battery_topic, self.navigation_status_topic, self.plan_topic):
            if not isinstance(value, str) or not ROS_TOPIC.fullmatch(value):
                raise Rejected('INVALID_ROS_TOPIC')
        for value in (self.environment_topic, self.localization_topic):
            if value is not None and (not isinstance(value, str) or not ROS_TOPIC.fullmatch(value)):
                raise Rejected('INVALID_ROS_TOPIC')
        if not isinstance(self.base_frame, str) or not TF_FRAME.fullmatch(self.base_frame) or self.base_frame == 'map':
            raise Rejected('INVALID_TF_FRAME')
        if self.mode_status_path is not None and (
                not isinstance(self.mode_status_path, str) or not Path(self.mode_status_path).is_absolute() or
                '..' in Path(self.mode_status_path).parts):
            raise Rejected('ABSOLUTE_PATH_REQUIRED')
        topics(self.topic_prefix)

    @classmethod
    def load(cls, filename):
        try:
            return cls(**decode(Path(filename).read_bytes(), limit=16384))
        except (OSError, TypeError):
            raise Rejected('INVALID_CONFIG') from None


def instant(wall):
    return datetime.fromtimestamp(wall, timezone.utc).isoformat(timespec='milliseconds').replace('+00:00', 'Z')


def simplify(points, max_points=PLAN_MAX_POINTS, min_spacing=PLAN_MIN_SPACING_M):
    """At most max_points of the path at cm precision, keeping both ends; display only."""
    kept = []
    for x, y in points:
        if not kept or math.hypot(x - kept[-1][0], y - kept[-1][1]) >= min_spacing:
            kept.append((x, y))
    if len(points) > 1 and kept[-1] != points[-1]:
        kept.append(points[-1])
    if len(kept) > max_points:
        step = (len(kept) - 1) / (max_points - 1)
        kept = [kept[round(i * step)] for i in range(max_points)]
    return [[round(x, 2), round(y, 2)] for x, y in kept]


def fit_mode_maps(value):
    """Shorten mode.maps until the sample fits the 4096-byte envelope: an oversized sample is dropped
    whole (pose and battery included). The active and previous maps are always kept."""
    mode = value['mode']
    keep = {mode.get('activeMap'), mode.get('previousMap')}
    maps = list(mode.get('maps') or [])
    while True:
        try:
            canonical(value)
            return
        except Rejected:
            for index in range(len(maps) - 1, -1, -1):
                if maps[index] not in keep:
                    del maps[index]
                    break
            else:
                return  # nothing left to drop; canonical() still reports the oversize sample
            mode['maps'] = list(maps)


class TelemetryState:
    """Latest observations only; stale values are reported as null, never guessed."""

    def __init__(self, monotonic=time.monotonic, environment_source=False, localization_source=False,
                 mode_status_path=None, host_metrics=None):
        self.monotonic = monotonic
        self.mode_status_path = mode_status_path
        self.host_metrics = HostMetrics() if host_metrics is None else host_metrics
        self.pose = self.battery = self.navigation = self.plan = None
        self.sensor_battery = None
        self.sensor_battery_filtered = None
        self.sensor_battery_seen = False
        self.environment_source = environment_source
        self.environment = None
        self.localization_source = localization_source
        self.localization = self.covariance = None

    def on_localization_status(self, raw):
        """'<START_POSE_*> <AMCL_ACTIVE|AMCL_INACTIVE> <LOCALIZATION_READY|LOCALIZATION_UNVERIFIED>'; anything else clears it."""
        words = raw.split(' ') if isinstance(raw, str) else []
        mission_id = words[3] if len(words) == 4 else None
        if (len(words) not in (3, 4) or words[0] not in LOCALIZATION_STATUS or words[1] not in ('AMCL_ACTIVE', 'AMCL_INACTIVE')
                or words[2] not in ('LOCALIZATION_READY', 'LOCALIZATION_UNVERIFIED')
                or mission_id is not None and (words[2] != 'LOCALIZATION_UNVERIFIED'
                    or not mission_id.isascii() or not mission_id.isdecimal() or len(mission_id) > 19
                    or not 0 < int(mission_id) <= 9223372036854775807)):
            self.localization = None
            return
        status = dict(status='READY' if words[2] == 'LOCALIZATION_READY' else 'UNVERIFIED',
                      startPose=LOCALIZATION_STATUS[words[0]], amcl='ACTIVE' if words[1] == 'AMCL_ACTIVE' else 'INACTIVE')
        if mission_id is not None:
            status['missionId'] = int(mission_id)
        self.localization = (status, self.monotonic())

    def on_covariance(self, covariance):
        """Standard deviations from the latest /amcl_pose; an unusable covariance reports null."""
        try:
            if len(covariance) != 36 or any(isinstance(covariance[i], (bool, str)) for i in (0, 7, 35)):
                raise ValueError
            values = [float(covariance[i]) for i in (0, 7, 35)]
            if not all(math.isfinite(v) and v >= 0 for v in values):
                raise ValueError
            sigma = [math.sqrt(v) for v in values]
            self.covariance = (None if any(v > SIGMA_MAX for v in sigma) else
                               dict(x=round(sigma[0], 3), y=round(sigma[1], 3), yaw=round(sigma[2], 3)))
        except (TypeError, ValueError, IndexError):
            self.covariance = None

    def on_plan(self, frame_id, points):
        """Nav2 global plan in the map frame; an empty or invalid plan clears the previous one."""
        points = list(points)
        if (frame_id.lstrip('/') != 'map' or len(points) < 2 or
                not all(math.isfinite(v) and abs(v) <= 1000 for point in points for v in point)):
            self.plan = None
            return
        path = simplify(points)
        self.plan = (path, self.monotonic()) if len(path) >= 2 else None

    def on_pose(self, frame_id, x, y, qz, qw, age_seconds=0.0, source=None):
        """age_seconds is the age of the stamped TF or AMCL observation."""
        yaw = math.atan2(2.0 * qw * qz, 1.0 - 2.0 * qz * qz)
        if frame_id.lstrip('/') != 'map' or not all(math.isfinite(v) for v in (x, y, yaw, age_seconds)):
            return
        if abs(x) > 1000 or abs(y) > 1000:
            return
        # AMCL future-dates map->odom by its transform tolerance; never report a negative age.
        observed = self.monotonic() - max(0.0, age_seconds)
        if self.pose is not None and self.pose[1] > observed:
            return
        pose = dict(frameId='map', x=round(x, 3), y=round(y, 3), yaw=round(yaw, 4))
        if source in ('AMCL', 'ODOMETRY'):
            pose['source'] = source
        self.pose = (pose, observed)

    def on_battery(self, millivolts):
        if type(millivolts) is int and 0 < millivolts <= 65535:
            self.battery = (millivolts, self.monotonic())

    def on_navigation_status(self, raw):
        try:
            value = json.loads(raw)
            if (not isinstance(value, dict) or type(value.get('faulted')) is not bool or
                    type(value.get('graph_ready')) is not bool):
                return
            self.navigation = (dict(armed=value.get('execution') is not None, faulted=value['faulted'],
                                    graphReady=value['graph_ready']), self.monotonic())
        except (ValueError, TypeError):
            return

    def on_environment(self, raw):
        """Accept only the monitor's strict depth-one topic representation."""
        try:
            value = json.loads(raw)
            if not isinstance(value, dict) or type(value.get('available')) is not bool:
                raise ValueError
            if not value['available']:
                if set(value) != {'available'}:
                    raise ValueError
                self.environment = None
                self.sensor_battery = None
                self.sensor_battery_filtered = None
                return
            required = {'available', 'mq2RawAdc', 'mq135RawAdc', 'temperatureC', 'humidityPct', 'uptimeMs'}
            optional = {'mq2', 'mq135', 'batteryMillivolts', 'mq2Adc', 'mq135Adc'}
            keys = set(value)
            if not required.issubset(keys) or not keys.issubset(required | optional):
                raise ValueError
            for key in ('mq2RawAdc', 'mq135RawAdc'):
                item = value[key]
                if item is not None and (type(item) is not int or not 0 <= item <= 65535):
                    raise ValueError
            if type(value['uptimeMs']) is not int or value['uptimeMs'] < 0:
                raise ValueError
            sensor_mv = value.get('batteryMillivolts')
            if sensor_mv is not None and (type(sensor_mv) is not int or not 0 < sensor_mv <= 25000):
                raise ValueError
            for key, lower, upper in (('temperatureC', -50, 150), ('humidityPct', 0, 100)):
                item = value[key]
                if item is not None and (type(item) not in (int, float) or not math.isfinite(item)
                                         or not lower <= item <= upper):
                    raise ValueError
            sample = dict(mq2RawAdc=value['mq2RawAdc'], mq135RawAdc=value['mq135RawAdc'],
                          temperatureC=None if value['temperatureC'] is None else round(value['temperatureC'], 1),
                          humidityPct=None if value['humidityPct'] is None else round(value['humidityPct'], 1))
            filtered = 'mq2Adc' in value
            if filtered != ('mq135Adc' in value):
                raise ValueError
            if filtered:
                for key in ('mq2Adc', 'mq135Adc'):
                    adc = value[key]
                    if adc is not None and (type(adc) is not int or not 0 <= adc <= 1023):
                        raise ValueError
                    sample[key] = adc
            for gas_key in ('mq2', 'mq135'):
                if not filtered and gas_key in value:
                    sample[gas_key] = _validate_gas_estimate(value[gas_key])
            self.environment = (sample, self.monotonic())
            if sensor_mv is not None:
                self.sensor_battery_seen = True
                now = self.monotonic()
                if (self.sensor_battery is None or
                        now - self.sensor_battery[1] > ENVIRONMENT_FRESH_SECONDS):
                    self.sensor_battery_filtered = float(sensor_mv)
                else:
                    self.sensor_battery_filtered += BATTERY_EMA_ALPHA * (sensor_mv - self.sensor_battery_filtered)
                filtered_millivolts = round(
                    self.sensor_battery_filtered / BATTERY_PUBLISH_QUANTUM_MV
                ) * BATTERY_PUBLISH_QUANTUM_MV
                self.sensor_battery = (int(filtered_millivolts), now)
            else:
                self.sensor_battery = None
                self.sensor_battery_filtered = None
        except (TypeError, ValueError, json.JSONDecodeError):
            # A malformed or unavailable source must never preserve an older healthy sample.
            self.environment = None
            self.sensor_battery = None
            self.sensor_battery_filtered = None

    def _fresh(self, item, limit):
        if item is None:
            return None, None
        age = self.monotonic() - item[1]
        return (item[0], age) if age <= limit else (None, None)

    def snapshot(self, boot_id, sequence, wall):
        pose, age = self._fresh(self.pose, POSE_FRESH_SECONDS)
        battery, _ = self._fresh(self.battery, BATTERY_FRESH_SECONDS)
        sensor_battery, _ = self._fresh(self.sensor_battery, ENVIRONMENT_FRESH_SECONDS)
        if self.sensor_battery_seen:
            battery = sensor_battery
        navigation, _ = self._fresh(self.navigation, NAVIGATION_FRESH_SECONDS)
        if pose is not None:
            pose = dict(pose, ageMs=int(age * 1000))
        value = dict(schemaVersion=2, type='TELEMETRY', robotId='hsmibot', bootId=boot_id,
                     sequence=sequence, sentAt=instant(wall), pose=pose,
                     batteryMillivolts=battery, navigation=navigation)
        plan, plan_age = self._fresh(self.plan, PLAN_FRESH_SECONDS)
        if plan is not None:
            # Optional key: omitted (not null) so Backends that predate it keep accepting idle telemetry.
            value['plan'] = dict(frameId='map', ageMs=int(plan_age * 1000), points=plan)
        if self.environment_source:
            environment, environment_age = self._fresh(self.environment, ENVIRONMENT_FRESH_SECONDS)
            value['environment'] = (None if environment is None else
                                    dict(ageMs=max(0, int(environment_age * 1000)), **environment))
        if self.localization_source:
            localization, localization_age = self._fresh(self.localization, LOCALIZATION_FRESH_SECONDS)
            value['localization'] = (None if localization is None else
                                     dict(localization, ageMs=max(0, int(localization_age * 1000)),
                                          covariance=self.covariance))
        # Optional key: the Teleop ceilings this robot will actually accept, so the Web App can offer the
        # speeds the Gateway admits instead of a hard-coded guess. Read through the same shared rule the
        # Gateway enforces; 0.0 is a robot that refuses Teleop, which is reported rather than hidden.
        value['teleop'] = dict(maxLinearSpeed=round(max_linear_speed(), 3),
                               maxAngularSpeed=round(float(TELEOP_MAX_ANGULAR_SPEED), 3))
        # Optional key: Pi host facts for the Settings page. Older Backends reject unknown keys, so
        # this Robot must be deployed after a Backend that accepts `host`.
        if self.host_metrics is not False:
            try:
                host = self.host_metrics.sample()
            except Exception:
                host = None
            if isinstance(host, dict):
                value['host'] = host
        if self.mode_status_path is not None:
            # docs/contracts/mapping-studio-v1.md section 3; age from the Mode Manager's own updatedAt.
            present, mode = telemetry_mode(self.mode_status_path, wall)
            if present:
                value['mode'] = mode
                if mode is not None:
                    fit_mode_maps(value)
        canonical(value)
        return value


class TelemetryPublisher:
    def __init__(self, config, mqtt=None):
        if mqtt is None:
            import paho.mqtt.client as mqtt
        self.mqtt, self.config = mqtt, config
        self.connected = False
        self.started = False
        self.topic = topics(config.topic_prefix)['TELEMETRY']
        self.client = mqtt.Client(callback_api_version=mqtt.CallbackAPIVersion.VERSION2,
            client_id=config.client_id, protocol=mqtt.MQTTv5, transport='tcp', reconnect_on_failure=True)
        context = ssl.create_default_context(ssl.Purpose.SERVER_AUTH, cafile=config.ca_file)
        context.minimum_version = ssl.TLSVersion.TLSv1_2
        context.verify_mode = ssl.CERT_REQUIRED
        context.check_hostname = True
        self.client.tls_set_context(context)
        password = private_file(config.password_file, 1024).decode('utf-8').rstrip('\n')
        if not password or '\n' in password or '\r' in password or '\x00' in password:
            raise Rejected('INVALID_PASSWORD_FILE')
        self.client.username_pw_set(config.username, password)
        self.client.reconnect_delay_set(min_delay=1, max_delay=10)
        self.client.max_queued_messages_set(1)
        self.client.on_connect = self.on_connect
        self.client.on_disconnect = self.on_disconnect

    def start(self):
        from paho.mqtt.packettypes import PacketTypes
        from paho.mqtt.properties import Properties
        props = Properties(PacketTypes.CONNECT)
        props.SessionExpiryInterval = 0  # latest state only; nothing to resume
        self.client.connect_async(self.config.broker_host, port=self.config.broker_port,
                                  keepalive=30, clean_start=True, properties=props)
        self.started = True
        self.client.loop_start()

    def on_connect(self, _client, _userdata, _flags, reason, _properties):
        self.connected = not reason.is_failure

    def on_disconnect(self, _client, _userdata, _flags, _reason, _properties):
        self.connected = False

    def publish(self, value):
        if not self.connected:
            return False
        from paho.mqtt.packettypes import PacketTypes
        from paho.mqtt.properties import Properties
        props = Properties(PacketTypes.PUBLISH)
        props.MessageExpiryInterval = MESSAGE_EXPIRY_SECONDS
        props.ContentType = 'application/json'
        info = self.client.publish(self.topic, canonical(value), qos=0, retain=False, properties=props)
        return info.rc == self.mqtt.MQTT_ERR_SUCCESS

    def close(self):
        self.connected = False
        self.client.disconnect()
        if self.started:
            self.client.loop_stop()
            self.started = False


class TelemetryLoop:
    def __init__(self, state, publisher, clock=time.time):
        self.state, self.publisher, self.clock = state, publisher, clock
        self.boot_id = uuid.uuid4().hex
        self.sequence = 0
        self.published = self.dropped = 0

    def tick(self):
        self.sequence += 1
        if self.publisher.publish(self.state.snapshot(self.boot_id, self.sequence, self.clock())):
            self.published += 1
        else:
            self.dropped += 1


def run(config):
    # Local imports are intentional: configuration checks cannot initialize ROS.
    import rclpy
    from rclpy.node import Node
    from rclpy.time import Time
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from nav_msgs.msg import Path as NavPath
    from std_msgs.msg import String, UInt16
    from tf2_ros import Buffer, TransformException, TransformListener

    def terminate(_signum, _frame):
        raise KeyboardInterrupt
    publisher = TelemetryPublisher(config)
    previous = signal.signal(signal.SIGTERM, terminate)
    rclpy.init(args=[])
    signal.signal(signal.SIGTERM, terminate)
    node = None
    try:
        node = Node('robot_mqtt_telemetry', enable_rosout=False, start_parameter_services=False)
        state = TelemetryState(environment_source=config.environment_topic is not None,
                               localization_source=config.localization_topic is not None,
                               mode_status_path=config.mode_status_path,
                               host_metrics=HostMetrics())
        loop = TelemetryLoop(state, publisher)

        def pose(msg):
            p = msg.pose.pose
            age = (node.get_clock().now() - Time.from_msg(msg.header.stamp)).nanoseconds / 1e9
            state.on_pose(msg.header.frame_id, p.position.x, p.position.y, p.orientation.z, p.orientation.w,
                          age_seconds=age, source='AMCL')
            state.on_covariance(msg.pose.covariance)
        node.create_subscription(PoseWithCovarianceStamped, config.pose_topic, pose, 1)
        node.create_subscription(UInt16, config.battery_topic, lambda msg: state.on_battery(msg.data), 1)
        node.create_subscription(String, config.navigation_status_topic,
                                 lambda msg: state.on_navigation_status(msg.data), 1)
        node.create_subscription(NavPath, config.plan_topic, lambda msg: state.on_plan(
            msg.header.frame_id, ((p.pose.position.x, p.pose.position.y) for p in msg.poses)), 1)
        if config.environment_topic is not None:
            node.create_subscription(String, config.environment_topic,
                                     lambda msg: state.on_environment(msg.data), 1)
        if config.localization_topic is not None:
            node.create_subscription(String, config.localization_topic,
                                     lambda msg: state.on_localization_status(msg.data), 1)
        # Read-only TF listener on the node's own executor; it publishes nothing.
        transforms = Buffer()
        TransformListener(transforms, node, spin_thread=False)

        def tf_pose():
            try:
                t = transforms.lookup_transform('map', config.base_frame, Time())
            except TransformException:
                return
            age = (node.get_clock().now() - Time.from_msg(t.header.stamp)).nanoseconds / 1e9
            p, r = t.transform.translation, t.transform.rotation
            state.on_pose('map', p.x, p.y, r.z, r.w, age_seconds=age, source='ODOMETRY')

        def tick():
            tf_pose()
            loop.tick()
        node.create_timer(float(config.period_seconds), tick)

        def report():
            print('TELEMETRY connected=%s published=%d dropped=%d' %
                  (publisher.connected, loop.published, loop.dropped), flush=True)
        node.create_timer(10.0, report)
        publisher.start()
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        publisher.close()
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        signal.signal(signal.SIGTERM, previous)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', required=True)
    action = parser.add_mutually_exclusive_group(required=True)
    action.add_argument('--check-config', action='store_true')
    action.add_argument('--run', action='store_true')
    args = parser.parse_args(argv)
    try:
        config = TelemetryConfig.load(args.config)
        if args.check_config:
            print('TELEMETRY_CONFIG_SHAPE_VALID')
            return 0
        if not config.enabled:
            raise Rejected('TELEMETRY_DISABLED')
        run(config)
        return 0
    except KeyboardInterrupt:
        return 0
    except Rejected as exc:
        print('TELEMETRY_BLOCKED: ' + exc.args[0], file=sys.stderr)
        return 2


if __name__ == '__main__':
    sys.exit(main())
