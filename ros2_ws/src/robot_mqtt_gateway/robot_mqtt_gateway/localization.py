"""Session-local physical confirmation plus live evidence; never grants a goal/lease.

No ROS imports until construction. JSON, AMCL ACTIVE and TF are individually
insufficient. Operator confirmation is in memory, revoked on evidence loss,
reinitialization/config change or Gateway restart. Trusted DDS is still required.
"""

import math
import time

from robot_agent.start_pose import configured_start, finite

STATUS_TOPIC = '/full/localization_status'
VERIFY_SERVICE = '/full/verify_localization'
MAX_AGE = 3.0  # Signal freshness in seconds, not a physical accuracy/clearance claim.

ALERT_STATIONARY_SECONDS = 30.0


class LocalizationState:
    """ROS-free decision used by the runtime monitor and offline tests."""

    def __init__(self):
        self.config = 'START_POSE_UNCONFIGURED'
        self.identity = None
        self.active = self.evidence = self.confirmed = False

    def update(self, config, identity, active, evidence):
        if identity != self.identity or not (config == 'START_POSE_CONFIGURED' and active and evidence):
            self.confirmed = False
        self.config, self.identity, self.active, self.evidence = config, identity, active, evidence

    def verify(self, confirmed):
        self.confirmed = (confirmed is True and self.config == 'START_POSE_CONFIGURED' and
                          self.active is True and self.evidence is True)
        return self.confirmed

    def ready(self):
        return (self.config == 'START_POSE_CONFIGURED' and self.active is True and
                self.evidence is True and self.confirmed is True)

    def reset(self):
        self.confirmed = False

    def status(self):
        return '{} {} {}'.format(self.config, 'AMCL_ACTIVE' if self.active else 'AMCL_INACTIVE',
                                'LOCALIZATION_READY' if self.ready() else 'LOCALIZATION_UNVERIFIED')


def covariance_within(covariance, sigma_xy, sigma_yaw):
    """AMCL pose covariance (row-major 6x6): x, y and yaw standard deviations inside the limits."""
    try:
        values = [covariance[i] for i in (0, 7, 35)]
        if len(covariance) != 36 or not all(finite(v) and v >= 0 for v in values):
            return False
    except (TypeError, IndexError):
        return False
    return (math.sqrt(values[0]) <= sigma_xy and math.sqrt(values[1]) <= sigma_xy and
            math.sqrt(values[2]) <= sigma_yaw)


class LocalizationGuard:
    def __init__(self, node, string_type, clock=time.monotonic, inspect=configured_start):
        from geometry_msgs.msg import PoseWithCovarianceStamped
        from lifecycle_msgs.srv import GetState
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
        from rclpy.duration import Duration
        from rclpy.time import Time
        from sensor_msgs.msg import LaserScan
        from std_srvs.srv import SetBool
        from tf2_ros import Buffer, TransformListener

        self.node, self.string_type, self.clock, self.inspect = node, string_type, clock, inspect
        self.state = LocalizationState()
        self.preparing_mission = None
        self.config, self.fingerprint = 'START_POSE_UNCONFIGURED', None
        self.lifecycle_checked = self.scan_received = float('-inf')
        self.lifecycle_requested = float('-inf')
        self.active = self.pose_seen = False
        self.pose_owner = None
        self.last_pose = None
        self.scan_stamp = None
        self.last_scan = None
        self.future = None
        self.Time, self.GetState = Time, GetState
        self.buffer = Buffer(cache_time=Duration(seconds=35))
        self.listener = TransformListener(self.buffer, node, spin_thread=False)
        self.client = node.create_client(GetState, '/amcl/get_state')
        self.scan = node.create_subscription(LaserScan, '/scan_raw', self._scan, qos_profile_sensor_data)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.pose = node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self._pose, latched)
        self.initial = node.create_subscription(PoseWithCovarianceStamped, '/initialpose', self._reset, 1)
        # Volatile status: robot-status must receive a new observation, never a latched READY.
        self.publisher = node.create_publisher(string_type, STATUS_TOPIC, 1)
        self.service = node.create_service(SetBool, VERIFY_SERVICE, self._verify)
        self.timer = node.create_timer(1.0, self._poll)

    def _reset(self, message=None, *, drop_pose=False):
        self.state.verify(False)
        self.pose_seen = False
        # /initialpose means the old AMCL pose is stale. Lifecycle blips must
        # not forget a latched pose that will not be published again.
        if drop_pose or message is not None:
            self.last_pose = None

    def _stamp_fresh(self, stamp, future_tolerance=0.1):
        if stamp is None:
            return False
        seconds = stamp.sec + stamp.nanosec / 1e9
        now = self.node.get_clock().now().nanoseconds / 1e9
        # AMCL forward-dates map->odom by transform_tolerance (1 s in pinned params).
        return seconds > 0 and -future_tolerance <= now - seconds <= MAX_AGE

    def _scan(self, msg):
        if (msg.header.frame_id and finite(msg.range_min) and finite(msg.range_max) and
                msg.range_max > msg.range_min >= 0 and
                any(finite(v) and msg.range_min <= v <= msg.range_max for v in msg.ranges)):
            self.scan_received, self.scan_stamp, self.last_scan = self.clock(), msg.header.stamp, msg
        else:
            self.scan_received, self.scan_stamp, self.last_scan = float('-inf'), None, None

    def _owner(self):
        endpoints = self.node.get_publishers_info_by_topic('/amcl_pose')
        if len(endpoints) != 1 or endpoints[0].node_name != 'amcl' or endpoints[0].node_namespace != '/':
            return None
        return bytes(endpoints[0].endpoint_gid)

    def _pose_valid(self, msg, owner):
        p, q, covariance = msg.pose.pose.position, msg.pose.pose.orientation, msg.pose.covariance
        return (msg.header.frame_id == 'map' and owner is not None and
                all(finite(v) for v in (p.x, p.y, p.z, q.x, q.y, q.z, q.w)) and
                abs(sum(v * v for v in (q.x, q.y, q.z, q.w)) - 1) < 0.001 and
                len(covariance) == 36 and all(finite(v) for v in covariance) and
                all(covariance[i] >= -1e-12 for i in (0, 7, 35)))

    def _pose(self, msg):
        # Humble invokes subscription callbacks with the message only.
        # Publisher discovery can lag the latched pose, so keep the message and
        # score it again once the single /amcl publisher is visible.
        owner = self._owner()
        if self.pose_owner is not None and owner != self.pose_owner:
            self._reset(drop_pose=True)
        self.last_pose = msg
        self.pose_owner = owner
        self.pose_seen = self._pose_valid(msg, owner)

    def _lifecycle(self, future):
        # Dropped requests must not revive ACTIVE after _poll already failed closed.
        if future is not self.future:
            return
        try:
            self.active = future.result().current_state.id == 3
        except Exception:
            self.active = False
        self.lifecycle_checked = self.clock()
        if not self.active:
            self._reset()

    def _poll(self):
        try:
            in_flight = self.future is not None and not self.future.done()
            if in_flight and self.clock() - self.lifecycle_requested <= MAX_AGE:
                # Still waiting on a timely answer; never keep a prior ACTIVE forever if the
                # service hangs, but do not open a second overlapping GetState either.
                pass
            elif self.client.service_is_ready():
                if in_flight:
                    # LIVE: a hung /amcl/get_state left future.done() false, so the old branch
                    # cleared ACTIVE once then never issued another call — FE saw AMCL_INACTIVE
                    # and CONFIRM_LOCALIZATION returned LOCALIZATION_EVIDENCE_MISSING until a
                    # Gateway relaunch. Abandon the stuck request and poll again.
                    self.active = False
                    self._reset()
                    self.future = None
                self.future = self.client.call_async(self.GetState.Request())
                self.lifecycle_requested = self.clock()
                self.future.add_done_callback(self._lifecycle)
            else:
                self.active = False
                self._reset()
                self.future = None
            self.ready()
        except Exception:
            self._reset()
            self.state.update(self.config, None, False, False)
        status = self.state.status()
        if self.preparing_mission is not None:
            status = status.rsplit(' ', 1)[0] + f' LOCALIZATION_UNVERIFIED {self.preparing_mission}'
        self.publisher.publish(self.string_type(data=status))

    def ready(self):
        active, identity = False, None
        try:
            self.config, self.fingerprint = self.inspect()
        except Exception:
            self.config, self.fingerprint = 'START_POSE_INVALID', None
        try:
            owner = self._owner()
            if owner != self.pose_owner:
                if self.pose_owner is not None and owner is not None:
                    self._reset(drop_pose=True)
                elif self.pose_owner is not None or owner is None:
                    self._reset()
                self.pose_owner = owner
            if owner is not None and self.last_pose is not None:
                self.pose_seen = self._pose_valid(self.last_pose, owner)
            active = (self.active and self.node.get_node_names_and_namespaces().count(('amcl', '/')) == 1 and
                      0 <= self.clock() - self.lifecycle_checked <= MAX_AGE)
            identity = (self.fingerprint, owner)
            tf = self._map_base()
            t, q = tf.transform.translation, tf.transform.rotation
            scan_age = self.clock() - self.scan_received
            evidence = (owner is not None and self.pose_seen and
                        0 <= scan_age <= MAX_AGE and
                        self._stamp_fresh(self.scan_stamp) and self._stamp_fresh(tf.header.stamp, 1.1) and
                        all(finite(v) for v in (t.x, t.y, t.z, q.x, q.y, q.z, q.w)) and
                        abs(sum(v * v for v in (q.x, q.y, q.z, q.w)) - 1) < 0.001)
            self.state.update(self.config, identity, bool(active), bool(evidence))
        except Exception:
            self.state.update(self.config, identity, bool(active), False)
        return self.state.ready()

    def _map_base(self):
        """AMCL stamps map->odom transform_tolerance ahead of odom. Try latest, then that horizon."""
        try:
            return self.buffer.lookup_transform('map', 'base_footprint', self.Time())
        except Exception:
            from rclpy.duration import Duration
            later = self.node.get_clock().now() + Duration(seconds=1.0)
            return self.buffer.lookup_transform('map', 'base_footprint', later)

    def pose(self):
        """(x, y) of base_footprint in map from a fresh transform, or None; read-only, never grants authority."""
        try:
            tf = self._map_base()
            t = tf.transform.translation
            if not self._stamp_fresh(tf.header.stamp, 1.1) or not all(finite(v) for v in (t.x, t.y)):
                return None
            return (float(t.x), float(t.y))
        except Exception:
            return None

    def scan_in_base(self):
        """Endpoints (N x 2, base_footprint frame) of the latest fresh scan for AUTO_LOCALIZE, or None; read-only."""
        msg = self.last_scan
        if msg is None or not 0 <= self.clock() - self.scan_received <= MAX_AGE:
            return None
        try:
            tf = self.buffer.lookup_transform('base_footprint', msg.header.frame_id, self.Time())
        except Exception:
            return None
        q, t = tf.transform.rotation, tf.transform.translation
        # x/y block of the base<-laser rotation; a laser mounted upside down mirrors its scan here.
        rotation = [[1 - 2 * (q.y * q.y + q.z * q.z), 2 * (q.x * q.y - q.z * q.w)],
                    [2 * (q.x * q.y + q.z * q.w), 1 - 2 * (q.x * q.x + q.z * q.z)]]
        from robot_mqtt_gateway.scan_match import scan_points
        return scan_points(msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max,
                           rotation, (t.x, t.y))

    def alert_amcl_pose(self, sigma_xy, sigma_yaw):
        """Read a recent AMCL estimate with bounded uncertainty, independently of operator confirmation."""
        pose = self.last_pose
        if (not self.active or not 0 <= self.clock() - self.lifecycle_checked <= MAX_AGE
                or not self.pose_seen or self.pose_owner is None or self._owner() != self.pose_owner or pose is None
                or not self._stamp_fresh(pose.header.stamp)
                or not covariance_within(pose.pose.covariance, sigma_xy, sigma_yaw)):
            return None
        p, q = pose.pose.pose.position, pose.pose.pose.orientation
        return (p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2)))

    def mission_sample(self, seeded_at, sigma_xy, sigma_yaw):
        self.ready()
        if not (self.state.active and self.state.evidence):
            return None
        pose = self.alert_amcl_pose(sigma_xy, sigma_yaw)
        if pose is None:
            return None
        stamp = self.last_pose.header.stamp
        sampled_at = stamp.sec + stamp.nanosec / 1e9
        return (sampled_at, pose) if sampled_at > seeded_at else None

    def stationary_through(self, event_at, *, max_elapsed=9.0):
        """Return the latest odometry timestamp if the robot stayed still from event_at."""
        try:
            latest = self.buffer.lookup_transform('odom', 'base_footprint', self.Time())
            last = latest.header.stamp.sec + latest.header.stamp.nanosec / 1e9
            if not self._stamp_fresh(latest.header.stamp) or last < event_at or last - event_at > max_elapsed:
                return None
            now = self.node.get_clock().now().nanoseconds / 1e9
            if now - last > 0.5:
                return None
            reference = latest.transform
            p, q = reference.translation, reference.rotation
            if not all(finite(v) for v in (p.x, p.y, q.x, q.y, q.z, q.w)):
                return None
            for index in range(math.ceil((last - event_at) / 0.2)):
                stamp = self.Time(nanoseconds=int((event_at + 0.2 * index) * 1e9))
                sample = self.buffer.lookup_transform('odom', 'base_footprint', stamp).transform
                s, r = sample.translation, sample.rotation
                if (not all(finite(v) for v in (s.x, s.y, r.x, r.y, r.z, r.w))
                        or math.hypot(s.x - p.x, s.y - p.y) > 0.03
                        or abs(q.x * r.x + q.y * r.y + q.z * r.z + q.w * r.w) < math.cos(math.radians(1.5))):
                    return None
            return last
        except Exception:
            return None

    def _verify(self, request, response):
        self.ready()  # Refresh evidence at the confirmation instant.
        accepted = self.state.verify(request.data and self.preparing_mission is None)
        response.success = accepted if request.data else True
        response.message = self.state.status()
        return response

    def reset(self):
        """A new /initialpose was published: the old AMCL pose and any confirmation are stale."""
        self._reset(drop_pose=True)

    def confirm_with_limits(self, sigma_xy, sigma_yaw):
        """The SetBool confirmation plus an AMCL covariance bound; a refused confirmation also revokes READY."""
        self.ready()  # Refresh evidence at the confirmation instant.
        pose = self.last_pose
        if pose is not None and not covariance_within(pose.pose.covariance, sigma_xy, sigma_yaw):
            self.state.verify(False)
            return 'LOCALIZATION_UNCERTAIN'
        if pose is None or not self.state.verify(True):
            self.state.verify(False)
            return 'LOCALIZATION_EVIDENCE_MISSING'
        return 'LOCALIZATION_CONFIRMED'

    def close(self):
        self._reset()
        self.listener.unregister()
        self.node.destroy_timer(self.timer)
        self.node.destroy_client(self.client)
        self.node.destroy_service(self.service)
        for subscription in (self.scan, self.pose, self.initial):
            self.node.destroy_subscription(subscription)
        self.node.destroy_publisher(self.publisher)
