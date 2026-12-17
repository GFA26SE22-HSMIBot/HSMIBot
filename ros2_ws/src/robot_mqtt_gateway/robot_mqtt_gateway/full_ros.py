"""One Gateway/Agent process owns navigation; DDS carries only a motor lease.

Graph checks are admission checks, not authentication. Enroll only trusted ROS
participants in this robot's DDS domain (or enforce SROS2 externally).
"""

import json
import math
import os
from pathlib import Path
import tempfile
import time
import uuid

from robot_agent.full_navigation import NavigationExecution
from robot_mqtt_gateway import auto_explore, full_protocol
from robot_mqtt_gateway.protocol import Rejected
from robot_mqtt_gateway.speed_policy import SpeedPolicy

# Internal Teleop session owned by frontier auto-mapping; never a browser sessionId.
AUTO_MAPPING_SESSION = '__auto_map__'

EFFECT_REQUEST = '/full/effect_request'
EFFECT_RESULT = '/full/effect_result'
# Best-effort stop for an abandoned effect (Backend CANCEL or execution timeout); never a new execution.
EFFECT_CANCEL = '/full/effect_cancel'
EFFECTS_NODE = 'robot_agent_effects'
EFFECTS_PUBLISHES = {EFFECT_RESULT, '/rosout', '/parameter_events'}
# One admitted Teleop sample authorizes motion for this long; the Backend stamps the same window
# into expiresAt. The motor lease is renewed from the local tick, well inside NavigationGate.LEASE_SECONDS,
# so Backend/MQTT jitter stops the robot instead of latching the motor gate into a permanent fault.
TELEOP_AUTHORITY_SECONDS = 0.35
TELEOP_LEASE_SECONDS = 0.25
NOMOTION_SERVICE = '/request_nomotion_update'
# One no-motion update re-weighs AMCL against one scan; a stationary robot needs several to converge.
NOMOTION_BURST = 10
NOMOTION_INTERVAL = 0.3
# /initialpose spread: 0.5 m standard deviation in x/y, 15 degrees in yaw.
INITIAL_POSE_VARIANCE_XY = 0.25
INITIAL_POSE_VARIANCE_YAW = (math.pi / 12) ** 2
# CONFIRM_LOCALIZATION refuses an AMCL estimate wider than these standard deviations (m, m, rad).
CONFIRM_SIGMA_XY = 0.30
CONFIRM_SIGMA_YAW = 0.35
SAVED_START_KEY = 'FE_INITIAL_POSE'
MAP_TOLERANCE = 1e-6
# Graphs FULL never accepts, in either mode.
LEGACY_FORBIDDEN = {'robot_mqtt_gateway', 'robot_agent', 'robot_agent_node', 'robot_agent_wait_only_test',
                    'odom_publisher', 'controller'}
# MAPPING (hsmibot_mapping.launch.py): SLAM and the FULL safety chain, no localization or navigation server.
MAPPING_REQUIRED = ('slam_toolbox', 'velocity_smoother', 'collision_monitor', 'minimal_motor_bridge',
                    'ros_robot_controller', 'robot_mqtt_gateway_full')
MAPPING_FORBIDDEN = LEGACY_FORBIDDEN | {'amcl', 'map_server', 'bt_navigator', 'controller_server', 'planner_server',
                                       'behavior_server', 'sim_motor_bridge', 'sim_rrc'}
# nav2_params stop_zone is only ~5 cm past the footprint (Nav2 inflation coordination). Mapping AUTO has
# no costmap, so enable a forward-biased box that actually stops before a wall contact at ~0.12 m/s.
AUTO_MAPPING_STOP_POINTS = (0.45, 0.28, 0.45, -0.28, -0.22, -0.28, -0.22, 0.28)
AUTO_MAPPING_SLOWDOWN_POINTS = (0.70, 0.40, 0.70, -0.40, -0.30, -0.40, -0.30, 0.40)
# Wall escape while stop polygon would zero all motion: briefly drop zones, reverse, then turn.
AUTO_ESCAPE_BACK_SPEED = -0.10
AUTO_ESCAPE_BACK_SECONDS = 0.70
AUTO_ESCAPE_TURN_SECONDS = 2.00  # ~46° at ANGULAR_SPEED 0.40 — enough to leave a flat wall
# After one escape, keep turning the same way briefly instead of re-arming reverse.
AUTO_ESCAPE_COOLDOWN_SECONDS = 1.50
# Sticky wall-follow direction (+1 CCW / left). Re-picking from frontier flips L/R and traps the robot.
AUTO_ESCAPE_SIGN = 1.0


def owner(node, topic, name, subscriptions=False):
    method = node.get_subscriptions_info_by_topic if subscriptions else node.get_publishers_info_by_topic
    found = method(topic)
    return len(found) == 1 and found[0].node_name == name and found[0].node_namespace == '/'


def execution_mode():
    """real is the fail-closed default. Only an explicit simulation value switches graphs."""
    value = os.environ.get('HSMIBOT_EXECUTION_MODE', 'real')
    return 'simulation' if value == 'simulation' else 'real'


class Patrol:
    """A PATROL_ZONE step: Nav2 legs and, at each stop, either a plain dwell (dwell-only form) or READ_ENVIRONMENT
    then the person check; one at a time."""

    def __init__(self, value):
        self.value, self.params = value, value['params']
        self.route = full_protocol.patrol_route(self.params)
        self.dwell = self.params['dwell_seconds'] if full_protocol.patrol_dwell_only(self.params) else None
        self.effect_seconds = None if self.dwell is not None else full_protocol.patrol_effect_seconds(self.params)
        self.leg = 0  # the leg in progress, or the stop it reached
        self.dwell_until = None  # monotonic end of the dwell at the current stop
        self.stops, self.environment = [], None

    @property
    def step(self):
        return self.value['step_id']


class ObstacleAttempt:
    """Wait-then-retry budget for one MOVE_TO_POINT goal or one PATROL_ZONE leg after Nav2 aborts."""

    def __init__(self, params, start_pose):
        self.params = params
        self.start_pose = start_pose
        self.retries_left = full_protocol.BLOCKED_MAX_RETRIES
        self.wait_until = None


class FullRos:
    def __init__(self, node, string_type, adapter, localization=None, configuration=None, twist_type=None,
                 pose_type=None, empty_type=None, local_map=None, mapping=None):
        self.node, self.string_type = node, string_type
        self.execution = NavigationExecution(adapter)
        self.active = None
        self.admitted_model = None
        # Temporary obstacle: stand still, then retry the same goal before PATH_BLOCKED / skip / stuck.
        self.obstacle = None
        # PATROL_ZONE owns the navigation execution and the effects agent until it reports; one stop result waits here.
        self.patrol = self.patrol_result = None
        # MOVE_TO_POINT abort from renew()/policy must still publish a terminal result (else journal stays IN_FLIGHT).
        self.nav_result = None
        # Spatial speed zones of the navigation step in progress; the published limit follows the localized pose.
        self.policy = self.policy_step = self.policy_base = self.applied_limit = None
        self.policy_base_angular = self.applied_angular = None
        self.sequence = 0
        self.session = uuid.uuid4().hex
        self.status = {}
        self.lease = node.create_publisher(string_type, '/full/execution_lease', 10)
        self.twist_type = twist_type
        self.teleop_velocity = (node.create_publisher(twist_type, '/full/cmd_vel_nav', 1)
                                if twist_type is not None else None)
        self.teleop_session = None
        self.teleop_sequence = -1
        self.teleop_command = None
        self.teleop_expiry = self.teleop_deadline = 0.0
        self.teleop_lease = -1
        self.teleop_epoch = 0
        # Same rule as the motor bridge and telemetry, so the ceiling the robot enforces is the
        # ceiling it reports: 0.0 refuses Teleop instead of quietly driving at some other speed.
        self.max_linear_speed = full_protocol.max_linear_speed()
        self.subscription = node.create_subscription(string_type, '/full/motor_status', self._status, 1)
        # WAIT and the non-motion effects never touch the motor lease or the Nav2 execution.
        self.local = self.local_started = self.effect_result = None
        self.effects = node.create_publisher(string_type, EFFECT_REQUEST, 1)
        self.effect_subscription = node.create_subscription(string_type, EFFECT_RESULT, self._effect, 1)
        self.effect_cancel = node.create_publisher(string_type, EFFECT_CANCEL, 1)
        if localization is None:
            from robot_mqtt_gateway.localization import LocalizationGuard
            localization = LocalizationGuard(node, string_type)
        self.localization = localization
        if configuration is None:
            from robot_mqtt_gateway.config_sync import UnconfiguredRuntime
            configuration = UnconfiguredRuntime()
        self.configuration = configuration
        # Localization operations: /initialpose only, never a goal, velocity or motor lease.
        self.pose_type, self.empty_type, self.local_map = pose_type, empty_type, local_map
        self.initial_pose = (node.create_publisher(pose_type, '/initialpose', 1)
                             if pose_type is not None else None)
        self.nomotion = (node.create_client(empty_type, NOMOTION_SERVICE)
                         if empty_type is not None else None)
        self.nomotion_remaining = 0
        if self.nomotion is not None:
            node.create_timer(NOMOTION_INTERVAL, self._nomotion_tick)
        self.match_field = None  # (registered map hashes, scan_match.MapField), built on first AUTO_LOCALIZE
        if mapping is None:
            # No Mode Manager status (or no mode directory) is NAVIGATION exactly as before.
            from robot_mqtt_gateway.mapping import MappingSupport
            mapping = MappingSupport()
        self.mapping = mapping
        # Mapping Studio: MANUAL Teleop wants zones off; AUTO frontier motion needs them on.
        # Launch starts with both off; this tracks the last successful SetParameters apply.
        self._collision_zones_enabled = None
        self._collision_zone_client = None
        # In-flight SetParameters desired state; never block+spin inside the 50 ms timer tick.
        self._collision_zones_pending = None
        self._collision_zones_pending_since = None
        self._collision_zone_generation = 0
        # STOP/SAVE must see idle while AUTO holds an internal Teleop lease; suspend the explorer
        # so the 50 ms tick cannot re-admit motion between _stop_auto_mapping and the idle check.
        self._auto_mapping_suspend = False
        # Nearest forward LiDAR hit (m) for AUTO wall escape; None until the first scan.
        self._auto_scan_front = None
        self._auto_scan_sub = None
        # None | ('back', deadline, sign) | ('turn', deadline, sign) — zones off while escaping.
        self._auto_escape = None
        # Prefer one turn side while stuck; reset when leaving AUTO/MAPPING.
        self._auto_escape_sign = AUTO_ESCAPE_SIGN
        self._auto_escape_cooldown_until = 0.0
        try:
            from sensor_msgs.msg import LaserScan
            self._auto_scan_sub = node.create_subscription(LaserScan, '/scan_raw', self._auto_scan, 1)
        except Exception:
            pass

    @property
    def faulted(self):
        return self.execution.faulted

    def _status(self, msg):
        try:
            value = json.loads(msg.data)
            required = {'deadline', 'execution', 'faulted', 'graph_ready'}
            optional = {'fault_reason', 'readiness_reason'}
            now = time.monotonic()
            # Motor bridge stamps deadline=now+0.3 every 50 ms. Under Nav2 load a delayed DDS
            # delivery can land after that absolute window; rejecting it clears status and
            # isolation_lost aborts an otherwise healthy patrol. Allow a short lag either side.
            if (not required <= set(value) or set(value) - required - optional or
                    type(value['deadline']) not in (int, float) or
                    not now - 0.5 < value['deadline'] <= now + 0.5 or
                    type(value['faulted']) is not bool or type(value['graph_ready']) is not bool or
                    any(value.get(key) is not None and not isinstance(value.get(key), str)
                        for key in optional)):
                raise ValueError()
            self.status = dict(value, _observed=now)
        except (ValueError, TypeError):
            self.status = {}

    def _effect(self, msg):
        try:
            value = json.loads(msg.data)
        except (ValueError, TypeError):
            return
        local = self.local
        # Only the first result for the step in flight counts; anything else is ignored.
        if (isinstance(value, dict) and local is not None and local['type'] != 'CONDITION' and
                self.effect_result is None and value.get('step_id') == local['step_id'] and
                value.get('workflow_id') == local['workflow_id']):
            self.effect_result = value

    def ready(self):
        # No Sync Now store is required: the goal itself is checked against the registered map at admission.
        # Never in MAPPING or while the Mode Manager switches the launch.
        return (self.mapping.navigation_allowed() and not self.faulted and not self.configuration.syncing
                and self.graph_ready() and self.localization.ready() is True)

    def effects_ready(self):
        """robot_agent_effects is the only reader of requests and the only writer of results, and writes nothing else."""
        try:
            nodes = self.node.get_node_names_and_namespaces()
            if nodes.count((EFFECTS_NODE, '/')) != 1:
                return False
            if not (owner(self.node, EFFECT_REQUEST, 'robot_mqtt_gateway_full') and
                    owner(self.node, EFFECT_REQUEST, EFFECTS_NODE, True) and
                    owner(self.node, EFFECT_RESULT, EFFECTS_NODE) and
                    owner(self.node, EFFECT_RESULT, 'robot_mqtt_gateway_full', True)):
                return False
            published = {topic for topic, _types in self.node.get_publisher_names_and_types_by_node(EFFECTS_NODE, '/')}
            return published <= EFFECTS_PUBLISHES
        except Exception:
            return False

    def local_ready(self, kind):
        if (self.faulted or self.configuration.syncing or self.active is not None or self.local is not None
                or self.patrol is not None or self.teleop_session is not None or not self.execution.idle()):
            return False
        return kind == 'wait' or self.effects_ready()

    def graph_ready(self):
        mode = execution_mode()
        if mode == 'simulation':
            required = ('robot_mqtt_gateway_full', 'robot_agent_nav2_adapter',
                        'sim_motor_bridge', 'sim_rrc', 'collision_monitor')
            motor_bridge, motor_sink = 'sim_motor_bridge', 'sim_rrc'
            forbidden = {'robot_mqtt_gateway', 'robot_agent', 'robot_agent_node',
                         'robot_agent_wait_only_test', 'odom_publisher', 'controller',
                         'minimal_motor_bridge', 'ros_robot_controller'}
        else:
            required = ('robot_mqtt_gateway_full', 'robot_agent_nav2_adapter',
                        'minimal_motor_bridge', 'ros_robot_controller', 'collision_monitor')
            motor_bridge, motor_sink = 'minimal_motor_bridge', 'ros_robot_controller'
            forbidden = {'robot_mqtt_gateway', 'robot_agent', 'robot_agent_node',
                         'robot_agent_wait_only_test', 'odom_publisher', 'controller',
                         'sim_motor_bridge', 'sim_rrc'}
        try:
            nodes = self.node.get_node_names_and_namespaces()
            for name in required:
                if nodes.count((name, '/')) != 1:
                    return False
            if any(name in forbidden for name, _namespace in nodes):
                return False
            if (self.node.get_publishers_info_by_topic('/robot_agent/step_request') or
                    self.node.get_subscriptions_info_by_topic('/robot_agent/step_request')):
                return False
            checks = (
                ('/full/execution_lease', 'robot_mqtt_gateway_full', False),
                ('/full/execution_lease', motor_bridge, True),
                ('/full/cmd_vel_smoothed', 'velocity_smoother', False),
                ('/full/cmd_vel_smoothed', 'collision_monitor', True),
                ('/full/cmd_vel_safe', 'collision_monitor', False),
                ('/full/cmd_vel_safe', motor_bridge, True),
                ('/full/set_motor', motor_bridge, False),
                ('/full/set_motor', motor_sink, True),
                ('/full/motor_status', motor_bridge, False),
                ('/full/navigate_to_pose/_action/status', 'bt_navigator', False),
            )
            if not all(owner(self.node, *check) for check in checks):
                return False
            # Humble's behavior_server has one publisher per behavior plugin; identity matters, not count.
            velocity_sources = self.node.get_publishers_info_by_topic('/full/cmd_vel_nav')
            if ({(v.node_name, v.node_namespace) for v in velocity_sources} !=
                    {('controller_server', '/'), ('behavior_server', '/'), ('robot_mqtt_gateway_full', '/')} or
                    not owner(self.node, '/full/cmd_vel_nav', 'velocity_smoother', True)):
                return False
            # bt_navigator's own goal_pose relay is inert only while nothing feeds its disabled topic.
            if self.node.get_publishers_info_by_topic('/full/disabled_goal_pose'):
                return False
            # Reject additional action clients, including RViz, on the FULL action.
            send_goal = '/full/navigate_to_pose/_action/send_goal'
            clients = []
            for name, ns in nodes:
                for service, _types in self.node.get_client_names_and_types_by_node(name, ns):
                    if service == '/full/disabled_navigate_through_poses/_action/send_goal' and name != 'bt_navigator':
                        return False
                    if service == send_goal:
                        clients.append(name)
            if sorted(clients) not in (['robot_agent_nav2_adapter'], ['bt_navigator', 'robot_agent_nav2_adapter']):
                return False
            observed = self.status.get('_observed', 0)
            return (self.status.get('faulted') is False and
                    self.status.get('graph_ready') is True and
                    time.monotonic() - observed < 1.0)
        except Exception:
            return False

    def mapping_graph_ready(self):
        """The MAPPING graph: SLAM plus the same FULL motor chain, the Gateway as the only velocity source."""
        if execution_mode() == 'simulation':
            return False
        try:
            nodes = self.node.get_node_names_and_namespaces()
            if any(nodes.count((name, '/')) != 1 for name in MAPPING_REQUIRED):
                return False
            if any(name in MAPPING_FORBIDDEN for name, _namespace in nodes):
                return False
            if (self.node.get_publishers_info_by_topic('/robot_agent/step_request') or
                    self.node.get_subscriptions_info_by_topic('/robot_agent/step_request')):
                return False
            checks = (
                ('/full/execution_lease', 'robot_mqtt_gateway_full', False),
                ('/full/execution_lease', 'minimal_motor_bridge', True),
                ('/full/cmd_vel_nav', 'robot_mqtt_gateway_full', False),
                ('/full/cmd_vel_nav', 'velocity_smoother', True),
                ('/full/cmd_vel_smoothed', 'velocity_smoother', False),
                ('/full/cmd_vel_smoothed', 'collision_monitor', True),
                ('/full/cmd_vel_safe', 'collision_monitor', False),
                ('/full/cmd_vel_safe', 'minimal_motor_bridge', True),
                ('/full/set_motor', 'minimal_motor_bridge', False),
                ('/full/set_motor', 'ros_robot_controller', True),
                ('/full/motor_status', 'minimal_motor_bridge', False),
            )
            if not all(owner(self.node, *check) for check in checks):
                return False
            observed = self.status.get('_observed', 0)
            return (self.status.get('faulted') is False and
                    self.status.get('graph_ready') is True and
                    time.monotonic() - observed < 1.0)
        except Exception:
            return False

    def teleop_graph_ready(self):
        """Teleop is checked against the graph of the declared mode; the other graph never qualifies."""
        return self.mapping_graph_ready() if self.mapping.mode() == 'MAPPING' else self.graph_ready()

    def dispatch(self, value):
        with self.configuration.gate:
            self._dispatch(value)

    def _publish_teleop(self, linear, angular):
        if self.teleop_velocity is None:
            raise RuntimeError('TELEOP_NOT_CONFIGURED')
        message = self.twist_type()
        message.linear.x, message.angular.z = float(linear), float(angular)
        self.teleop_velocity.publish(message)

    def stop_teleop(self):
        self.teleop_session = None
        self.teleop_sequence = -1
        self.teleop_command = None
        self.teleop_expiry = self.teleop_deadline = 0.0
        self.teleop_lease = -1
        self.lease.publish(self.string_type(data='{}'))
        if self.teleop_velocity is not None:
            self._publish_teleop(0.0, 0.0)

    def teleop(self, value):
        """Admit one manual sample; the caller validates wall-clock expiry and vectors."""
        linear, angular = float(value['linear']['x']), float(value['angular']['z'])
        stop = linear == 0.0 and angular == 0.0
        if stop:
            self.stop_teleop()
            if self.active is not None:
                self.cancel(self.active['step_id'])
            return 'STOPPED'
        now = time.monotonic()
        if (self.active is not None or self.local is not None or self.patrol is not None or
                not self.execution.idle()):
            raise Rejected('NAVIGATION_ACTIVE')
        # Option 2A: human Teleop is locked while frontier auto-mapping owns the cmd_vel path.
        if self.mapping.drive_mode() == 'AUTO':
            raise Rejected('AUTO_MAPPING_ACTIVE')
        if (self.teleop_velocity is None or self.max_linear_speed == 0.0 or
                abs(linear) > self.max_linear_speed or abs(angular) > full_protocol.TELEOP_MAX_ANGULAR_SPEED or
                not self.teleop_graph_ready()):
            raise Rejected('TELEOP_NOT_READY')
        # Only while Mapping: MANUAL Teleop stays free. Never touch NAVIGATION zone params.
        if self.mapping.mode() == 'MAPPING':
            self._sync_mapping_collision_zones(False)
        session, sequence = value['sessionId'], value['sequence']
        if self.teleop_session is not None and self.teleop_session != session and now < self.teleop_expiry:
            raise Rejected('TELEOP_SESSION_BUSY')
        if self.teleop_session == session and sequence <= self.teleop_sequence:
            raise Rejected('TELEOP_SEQUENCE_REPLAY')
        if self.teleop_session is None:
            self.teleop_epoch += 1
        self.teleop_session, self.teleop_sequence = session, sequence
        self.teleop_command = (linear, angular)
        self.teleop_expiry = now + TELEOP_AUTHORITY_SECONDS
        self._renew_teleop(now)
        return 'ACTIVE'

    def _stop_auto_mapping(self):
        """Release the internal AUTO Teleop session so STOP/SAVE can run while idle."""
        if self.teleop_session == AUTO_MAPPING_SESSION:
            self.stop_teleop()

    def _sync_mapping_collision_zones(self, enabled):
        """Apply stop/slowdown zone enablement on /collision_monitor. True on success or already applied.

        Must not spin the node from the motion timer: the runtime already uses a single-threaded
        spin_once loop, so waiting on call_async here never completes and AUTO never drives.
        """
        if self._collision_zones_enabled is enabled:
            return True
        # Tests inject a callable; production uses SetParameters on the live monitor.
        setter = getattr(self, 'set_collision_zones', None)
        if setter is not None:
            setter(enabled)
            self._collision_zones_enabled = enabled
            self._collision_zones_pending = None
            self._collision_zones_pending_since = None
            return True
        # Same desire already in flight: wait briefly, then resend if the callback was lost.
        if self._collision_zones_pending is enabled:
            started = self._collision_zones_pending_since
            if started is not None and time.monotonic() - started < 2.0:
                return False
            self._collision_zones_pending = None
            self._collision_zones_pending_since = None
        if self._collision_zone_client is None:
            try:
                from rcl_interfaces.srv import SetParameters
            except ImportError:
                return False
            create = getattr(self.node, 'create_client', None)
            if create is None:
                return False
            self._collision_zone_client = create(SetParameters, '/collision_monitor/set_parameters')
        client = self._collision_zone_client
        if not client.service_is_ready() and not client.wait_for_service(timeout_sec=0.05):
            return False
        try:
            from rcl_interfaces.srv import SetParameters
            from rclpy.parameter import Parameter
            request = SetParameters.Request()
            request.parameters = [
                Parameter('stop_zone.enabled', Parameter.Type.BOOL, enabled).to_parameter_msg(),
                Parameter('slowdown_zone.enabled', Parameter.Type.BOOL, enabled).to_parameter_msg(),
            ]
            # Enlarge polygons only while arming AUTO; leave yaml footprints when turning zones off.
            if enabled:
                request.parameters.extend([
                    Parameter('stop_zone.points', Parameter.Type.DOUBLE_ARRAY,
                              list(AUTO_MAPPING_STOP_POINTS)).to_parameter_msg(),
                    Parameter('slowdown_zone.points', Parameter.Type.DOUBLE_ARRAY,
                              list(AUTO_MAPPING_SLOWDOWN_POINTS)).to_parameter_msg(),
                ])
        except ImportError:
            # Unit tests inject a client that ignores the request body.
            request = object()
        self._collision_zone_generation += 1
        generation = self._collision_zone_generation
        self._collision_zones_pending = enabled
        self._collision_zones_pending_since = time.monotonic()
        future = client.call_async(request)

        def _done(fut, desired=enabled, gen=generation):
            if gen != self._collision_zone_generation:
                return  # superseded by a newer AUTO/MANUAL request
            if self._collision_zones_pending is desired:
                self._collision_zones_pending = None
                self._collision_zones_pending_since = None
            try:
                result = fut.result()
            except Exception:
                return
            if result is not None and all(item.successful for item in result.results):
                self._collision_zones_enabled = desired

        future.add_done_callback(_done)
        return False

    def _drive_auto_mapping(self, linear, angular):
        """Admit one frontier sample under the reserved AUTO session (bypasses the human lock)."""
        now = time.monotonic()
        if (self.teleop_velocity is None or self.max_linear_speed == 0.0 or
                abs(linear) > self.max_linear_speed or abs(angular) > full_protocol.TELEOP_MAX_ANGULAR_SPEED or
                not self.teleop_graph_ready()):
            return
        if (self.teleop_session is not None and self.teleop_session != AUTO_MAPPING_SESSION
                and now < self.teleop_expiry):
            return  # a human session still owns motion; wait for it to expire
        if self.teleop_session != AUTO_MAPPING_SESSION:
            self.teleop_epoch += 1
            self.teleop_sequence = 0
        self.teleop_sequence += 1
        self.teleop_session = AUTO_MAPPING_SESSION
        self.teleop_command = (float(linear), float(angular))
        self.teleop_expiry = now + TELEOP_AUTHORITY_SECONDS
        self._renew_teleop(now)

    def auto_mapping_tick(self):
        """Frontier explorer while MAPPING+AUTO; stops cleanly when driveMode leaves AUTO."""
        with self.configuration.gate:
            if self.mapping.mode() != 'MAPPING':
                # NAVIGATION owns collision_monitor params from nav2_params; do not rewrite them here.
                self._auto_mapping_suspend = False
                self._auto_escape = None
                self._auto_escape_sign = AUTO_ESCAPE_SIGN
                self._auto_escape_cooldown_until = 0.0
                self._stop_auto_mapping()
                return
            if self._auto_mapping_suspend or self.mapping.drive_mode() != 'AUTO':
                # STOP/SAVE suspend, or MANUAL: keep the internal lease cleared.
                if self.mapping.drive_mode() != 'AUTO':
                    self._auto_mapping_suspend = False
                    self._auto_escape = None
                    self._auto_escape_sign = AUTO_ESCAPE_SIGN
                    self._auto_escape_cooldown_until = 0.0
                    self._sync_mapping_collision_zones(False)
                self._stop_auto_mapping()
                return
            if (self.active is not None or self.local is not None or self.patrol is not None or
                    not self.execution.idle() or self.faulted):
                self._auto_escape = None
                self._stop_auto_mapping()
                return
            now = time.monotonic()
            # Escape must drop stop zones: Humble "stop" zeros the whole Twist, so reverse/turn
            # cannot free the robot while the wall remains inside the polygon.
            if self._auto_escape is not None:
                if not self._sync_mapping_collision_zones(False):
                    self._stop_auto_mapping()
                    return
                command = self._auto_escape_command(now)
                if command is None:
                    # Turn finished: cooldown keeps the same turn side instead of reverse↔flip.
                    self._auto_escape_cooldown_until = now + AUTO_ESCAPE_COOLDOWN_SECONDS
                    self._stop_auto_mapping()
                    return
                linear, angular = command
                self._drive_auto_mapping(linear, angular)
                return
            if not self._sync_mapping_collision_zones(True):
                self._stop_auto_mapping()
                return
            front = self._auto_scan_front
            if front is not None and front < auto_explore.BLOCK_RANGE:
                sign = self._auto_escape_sign if self._auto_escape_sign else AUTO_ESCAPE_SIGN
                self._auto_escape_sign = sign
                if now < self._auto_escape_cooldown_until:
                    # Still blocked after reverse+turn: keep pivoting same way, no second reverse.
                    if not self._sync_mapping_collision_zones(False):
                        self._stop_auto_mapping()
                        return
                    self._drive_auto_mapping(0.0, sign * auto_explore.ANGULAR_SPEED)
                    return
                self._auto_escape = ('back', now + AUTO_ESCAPE_BACK_SECONDS, sign)
                self._sync_mapping_collision_zones(False)
                self._stop_auto_mapping()
                return
            # Clear path ahead: allow a fresh reverse if we hit another wall later, same sticky side.
            self._auto_escape_cooldown_until = 0.0
            linear, angular = auto_explore.explore_command(
                self.mapping.grid, self._explore_pose(), front_range=front)
            if linear == 0.0 and angular == 0.0:
                self._stop_auto_mapping()
                return
            self._drive_auto_mapping(linear, angular)

    def _auto_escape_command(self, now):
        """(linear, angular) for the current escape phase, or None to wait / just finished starting."""
        escape = self._auto_escape
        if escape is None:
            return None
        phase = escape[0]
        if phase == 'back':
            _, deadline, sign = escape
            if now < deadline:
                return AUTO_ESCAPE_BACK_SPEED, 0.0
            self._auto_escape = ('turn', now + AUTO_ESCAPE_TURN_SECONDS, sign)
            return 0.0, sign * auto_explore.ANGULAR_SPEED
        if phase == 'turn':
            _, deadline, sign = escape
            if now < deadline:
                return 0.0, sign * auto_explore.ANGULAR_SPEED
            self._auto_escape = None
            return None
        self._auto_escape = None
        return None

    def _auto_scan(self, msg):
        """Cache the nearest valid hit in a ±40° forward cone for AUTO obstacle escape."""
        try:
            angle = float(msg.angle_min)
            step = float(msg.angle_increment)
            rmin, rmax = float(msg.range_min), float(msg.range_max)
            best = None
            for value in msg.ranges:
                range_m = float(value)
                if rmin <= range_m <= rmax and abs(angle) <= 0.70:  # ~40°
                    if best is None or range_m < best:
                        best = range_m
                angle += step
            self._auto_scan_front = best
        except Exception:
            return

    def _renew_teleop(self, now):
        """Republish the admitted sample and a fresh short lease under the same execution token."""
        self.teleop_lease += 1
        self.teleop_deadline = now + TELEOP_LEASE_SECONDS
        lease = dict(execution='teleop:%s:%d' % (self.teleop_session, self.teleop_epoch),
                     sequence=self.teleop_lease, deadline=self.teleop_deadline)
        self.lease.publish(self.string_type(data=json.dumps(lease, allow_nan=False)))
        self._publish_teleop(*self.teleop_command)

    def teleop_tick(self):
        if self.teleop_session is None:
            return
        now = time.monotonic()
        if now >= self.teleop_expiry:
            self.stop_teleop()
            return
        self._renew_teleop(now)

    def _dispatch(self, value):
        if value['type'] != 'NAVIGATE':
            kind = 'wait' if value['type'] == 'CONDITION' else 'effect'
            if not self.local_ready(kind):
                raise RuntimeError('FULL_ADMISSION_FAILED')
            self.local, self.local_started, self.effect_result = value, time.monotonic(), None
            if kind == 'effect':
                self.effects.publish(self.string_type(data=json.dumps(value, allow_nan=False, separators=(',', ':'))))
            return
        if value.get('action') == 'PATROL_ZONE':
            params = value['params']
            # Every leg is admitted before the robot moves at all; each is checked again when it starts.
            needs_effects = not full_protocol.patrol_dwell_only(params)
            if (not self.ready() or not self.idle() or self.active is not None or
                    (needs_effects and not self.effects_ready()) or
                    not self._policy_enforceable(params) or
                    not all(self.configuration.navigation_permitted(full_protocol.patrol_leg(params, point))
                            for point in params['waypoints'])):
                raise RuntimeError('FULL_ADMISSION_FAILED')
            self._set_policy(value['step_id'], params)
            self.patrol = Patrol(value)
            self._start_leg()
            return
        if (not self.ready() or self.active is not None or self.local is not None or self.patrol is not None or
                self.teleop_session is not None or not self._policy_enforceable(value['params']) or
                not self.configuration.navigation_permitted(value['params'])):
            raise RuntimeError('FULL_ADMISSION_FAILED')
        self.active = value
        self.admitted_model = self.configuration.world_model
        self._set_policy(value['step_id'], value['params'])
        self.obstacle = ObstacleAttempt(value['params'], self._pose())
        self.execution.start(self._goal(value['params']))

    def _start_leg(self):
        patrol = self.patrol
        leg = full_protocol.patrol_leg(patrol.params, patrol.route[patrol.leg])
        self.active = dict(patrol.value, params=leg)
        self.admitted_model = self.configuration.world_model
        self.obstacle = ObstacleAttempt(leg, self._pose())
        self.execution.start(self._goal(leg))

    def _begin_blocked_wait(self):
        """Stand still after a Nav2 abort: no motor authority while waiting for a temporary obstacle to clear."""
        self.lease.publish(self.string_type(data='{}'))
        self.obstacle.wait_until = time.monotonic() + full_protocol.BLOCKED_WAIT_SECONDS

    def _retry_blocked_goal(self):
        """Resume the same goal after BLOCKED_WAIT; caller already drained the previous Nav2 outcome."""
        attempt = self.obstacle
        attempt.wait_until = None
        attempt.retries_left -= 1
        if not self.execution.clear_fault():
            return False
        try:
            self.execution.start(self._goal(attempt.params))
        except RuntimeError:
            return False
        return True

    def _navigation_error(self, timed_out):
        """Classify a terminal navigation failure after the blocked wait/retry budget is spent."""
        return full_protocol.classify_navigation_failure(timed_out, self.obstacle.start_pose if self.obstacle else None,
                                                         self._pose())

    def _clear_obstacle(self):
        self.obstacle = None

    def _goal(self, params):
        """The adapter's goal: never the zones or max_angular, and a max_speed already lowered for the current pose."""
        goal = {key: item for key, item in params.items() if key not in ('speed_zones', 'max_angular')}
        limit = self._policy_limit()
        if limit is not None:
            goal['max_speed'] = limit
        self._apply_angular_limit()
        return goal

    def _policy_enforceable(self, params):
        """speed_zones need an adapter that can change the linear limit of a running goal."""
        if 'speed_zones' in params and not callable(getattr(self.execution.adapter, 'set_speed_limit', None)):
            return False
        angular = params.get('max_angular', full_protocol.NAV_MAX_ANGULAR_SPEED)
        zones = params.get('speed_zones') or []
        needs_angular = angular < full_protocol.NAV_MAX_ANGULAR_SPEED or any(
            zone.get('max_angular', full_protocol.NAV_MAX_ANGULAR_SPEED) < full_protocol.NAV_MAX_ANGULAR_SPEED
            for zone in zones)
        return (not needs_angular) or callable(getattr(self.execution.adapter, 'set_angular_limit', None))

    def _set_policy(self, step, params):
        zones = params.get('speed_zones')
        self.policy = SpeedPolicy(full_protocol.speed_zones(zones)) if zones else None
        # full_protocol.parameters defaults max_speed to 0.2; a zone limit needs a number to compare with.
        self.policy_step = step
        self.policy_base = params.get('max_speed', 0.2 if zones else None)
        self.policy_base_angular = params.get('max_angular', full_protocol.NAV_MAX_ANGULAR_SPEED)
        self.applied_limit = None
        self.applied_angular = None

    def _clear_policy(self, step=None):
        if step is None or self.policy_step == step:
            self.policy = self.policy_step = self.policy_base = self.applied_limit = None
            self.policy_base_angular = self.applied_angular = None

    def _pose(self):
        pose = getattr(self.localization, 'pose', None)
        try:
            return pose() if callable(pose) else None
        except Exception:
            return None

    def _explore_pose(self):
        """(x, y, yaw) of base_footprint in map for frontier steering, or None when TF is cold."""
        buffer = getattr(self.localization, 'buffer', None)
        if buffer is None:
            return None
        try:
            from rclpy.time import Time
            tf = buffer.lookup_transform('map', 'base_footprint', Time())
            t, q = tf.transform.translation, tf.transform.rotation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            if not all(math.isfinite(v) for v in (t.x, t.y, yaw)):
                return None
            return (float(t.x), float(t.y), float(yaw))
        except Exception:
            return None

    def _policy_limits(self):
        """Linear and angular maxima for the current pose."""
        base_linear = self.policy_base
        base_angular = self.policy_base_angular if self.policy_base_angular is not None else full_protocol.NAV_MAX_ANGULAR_SPEED
        if self.policy is None:
            return base_linear, base_angular
        linear, angular = self.policy.limits(base_linear, base_angular, self._pose())
        self.applied_limit = linear
        return linear, angular

    def _policy_limit(self):
        """The max_speed to start a goal with: the step's own, or a lower zone limit at the current pose."""
        return self._policy_limits()[0]

    def _apply_angular_limit(self):
        """Apply the command/zone angular ceiling when it is below the Nav2 default."""
        _linear, angular = self._policy_limits()
        if angular == self.applied_angular:
            return
        setter = getattr(self.execution.adapter, 'set_angular_limit', None)
        if angular < full_protocol.NAV_MAX_ANGULAR_SPEED or self.applied_angular is not None:
            if not callable(setter):
                if angular < full_protocol.NAV_MAX_ANGULAR_SPEED:
                    raise RuntimeError('ANGULAR_LIMIT_NOT_APPLIED')
            else:
                setter(angular)
        self.applied_angular = angular

    def _apply_policy(self, step):
        """Each lease tick: publish a new limit as soon as the footprint enters or clearly leaves a zone."""
        if self.policy_step != step:
            return
        if self.policy is None:
            self._apply_angular_limit()
            return
        limit = self.policy.limit(self.policy_base, self._pose())
        if limit != self.applied_limit:
            self.execution.adapter.set_speed_limit(limit)
            self.applied_limit = limit
        self._apply_angular_limit()

    def _start_effect(self, action):
        """A stop effect under its own step_id, so the effects agent and EFFECT_CANCEL address only this read."""
        patrol = self.patrol
        point = patrol.params['waypoints'][patrol.leg]
        params = (full_protocol.patrol_environment(patrol.params) if action == 'READ_ENVIRONMENT'
                  else full_protocol.patrol_vision(patrol.params, point))
        value = dict(workflow_id=patrol.value['workflow_id'], step_id='%s:stop%d:%s' % (patrol.step, patrol.leg, action),
                     type='SENSE_AND_DETECT', action=action, params=params)
        self.local, self.local_started, self.effect_result = value, time.monotonic(), None
        self.effects.publish(self.string_type(data=json.dumps(value, allow_nan=False, separators=(',', ':'))))

    @staticmethod
    def _stop_output(request, result):
        """The bounded output of a stop effect, or None when it failed, timed out or is unusable."""
        if not isinstance(result, dict) or result.get('status') != 'SUCCEEDED':
            return None
        try:
            return full_protocol.compact(dict(action=request['action'], input=request['params']), result.get('output'))
        except Rejected:
            return None

    def _end_patrol(self, status, output=None, error=None):
        value, self.patrol = self.patrol.value, None
        self._clear_obstacle()
        self._clear_policy(value['step_id'])
        return dict(workflow_id=value['workflow_id'], step_id=value['step_id'], status=status,
                    output={} if output is None else output, error=error)

    def _patrol_succeeded(self):
        stops = self.patrol.stops
        reached = any(stop.get('status', full_protocol.STOP_REACHED) == full_protocol.STOP_REACHED for stop in stops)
        if not reached:
            return self._end_patrol('FAILED', error=full_protocol.PATROL_ALL_BLOCKED)
        return self._end_patrol('SUCCEEDED', dict(
            action='PATROL_ZONE', stops=stops,
            person_detected=any(bool(stop['person_count']) for stop in stops)))

    def _next_leg(self):
        patrol = self.patrol
        patrol.leg += 1
        if patrol.leg == len(patrol.route):
            return self._patrol_succeeded()
        leg = full_protocol.patrol_leg(patrol.params, patrol.route[patrol.leg])
        with self.configuration.gate:
            if not self.ready() or not self.execution.idle() or not self.configuration.navigation_permitted(leg):
                return self._end_patrol('FAILED', error='PATROL_NAVIGATION_NOT_READY')
            if self.execution.faulted and not self.execution.clear_fault():
                return self._end_patrol('FAILED', error='PATROL_NAVIGATION_NOT_READY')
            try:
                self._start_leg()
            except RuntimeError:
                self.active = None
                return self._end_patrol('FAILED', error='PATROL_NAVIGATION_NOT_READY')
        return None

    def _skip_blocked_leg(self):
        """PATH_BLOCKED on a visit leg: record SKIPPED_BLOCKED and continue; return-to-start just ends soft."""
        patrol = self.patrol
        self.lease.publish(self.string_type(data='{}'))
        self.active = None
        self._clear_obstacle()
        self.execution.clear_fault()
        if patrol.leg < len(patrol.params['waypoints']):
            patrol.stops.append(full_protocol.patrol_stop(None, None, status=full_protocol.STOP_SKIPPED_BLOCKED))
            return self._next_leg()
        # Could not return to the first Endpoint: keep whatever stops were reached.
        return self._patrol_succeeded()

    def _handle_leg_failure(self, result):
        timed_out = result is not None and getattr(result, 'timed_out', False)
        attempt = self.obstacle
        if attempt is not None and attempt.retries_left > 0 and not timed_out:
            self._begin_blocked_wait()
            return None
        error = self._navigation_error(bool(timed_out))
        if error == full_protocol.STUCK_NO_ESCAPE:
            outcome = self._end_patrol('FAILED', error=error)
            self.stop(fault=True)
            return outcome
        if error == 'NAVIGATION_EXECUTION_TIMEOUT':
            # A single leg that burned its Nav2 deadline is treated like a persistent block for skip policy.
            return self._skip_blocked_leg()
        return self._skip_blocked_leg()

    def _poll_patrol(self):
        patrol, local = self.patrol, self.local
        if self.obstacle is not None and self.obstacle.wait_until is not None:
            if time.monotonic() < self.obstacle.wait_until:
                return None
            if self._retry_blocked_goal():
                return None
            return self._handle_leg_failure(None)
        if patrol.dwell_until is not None:
            # Standing still at an Endpoint: no goal, no motor authority, nothing read.
            if time.monotonic() < patrol.dwell_until:
                return None
            patrol.dwell_until = None
            patrol.stops.append(full_protocol.patrol_stop(None, None, status=full_protocol.STOP_REACHED))
            return self._next_leg()
        if local is not None:
            reading = local['action'] == 'READ_ENVIRONMENT'
            result = self.effect_result
            if result is None:
                # A lost or stuck read only loses that reading; the patrol goes on.
                if time.monotonic() - self.local_started < patrol.effect_seconds[0 if reading else 1]:
                    return None
                self._abandon_local()
            else:
                self.local = self.effect_result = None
            output = self._stop_output(local, result)
            if reading:
                patrol.environment = output
                self._start_effect('ANALYZE_VISION')
                return None
            patrol.stops.append(full_protocol.patrol_stop(patrol.environment, output, status=full_protocol.STOP_REACHED))
            patrol.environment = None
            return self._next_leg()
        done, result = self.execution.poll()
        if not done or self.active is None:
            return None
        if result is None or not result.success:
            return self._handle_leg_failure(result)
        # Arrived: no motor authority while the robot stands at an Endpoint.
        self.lease.publish(self.string_type(data='{}'))
        self.active = None
        self._clear_obstacle()
        if patrol.leg < len(patrol.params['waypoints']):
            if patrol.dwell is not None:
                patrol.dwell_until = time.monotonic() + patrol.dwell
                return None
            self._start_effect('READ_ENVIRONMENT')
            return None
        return self._next_leg()  # back at the first Endpoint

    def renew(self, step, backend_left):
        # Admission validated the read-only map and frozen target. Idle-only swaps are
        # fenced by pointer identity here: no disk/hash/HTTPS work in the lease loop.
        if self.patrol is not None and self.patrol.step == step:
            if self.active is None or (self.obstacle is not None and self.obstacle.wait_until is not None):
                return  # standing at an Endpoint or blocked-wait: no goal, no motor authority
            if not self.ready() or self.configuration.world_model is not self.admitted_model:
                self.patrol_result = self._end_patrol('FAILED', error='PATROL_NAVIGATION_NOT_READY')
                self.stop(step, fault=True)
                return
        if self.obstacle is not None and self.obstacle.wait_until is not None and self.active is not None and self.active['step_id'] == step:
            return  # MOVE_TO_POINT blocked-wait: hold ownership without arming the motor
        if (self.active is None or self.active['step_id'] != step or not self.ready() or
                self.configuration.world_model is not self.admitted_model):
            # Same as patrol: zero the lease and report FAILED. Silent stop left MQTT IN_FLIGHT forever.
            if self.patrol is None and self.active is not None and self.active['step_id'] == step:
                self._fail_move('PATROL_NAVIGATION_NOT_READY')
            self.stop(step, fault=True)
            return
        if not self.execution.adapter.has_active_goal():
            # Server discovery / pending acceptance grants no motor authority.
            return
        try:
            self._apply_policy(step)
        except Exception:
            # A speed limit that cannot be applied must not keep motor authority.
            if self.patrol is not None and self.patrol.step == step:
                self.patrol_result = self._end_patrol('FAILED', error='SPEED_LIMIT_NOT_APPLIED')
            elif self.active is not None and self.active['step_id'] == step:
                self._fail_move('SPEED_LIMIT_NOT_APPLIED')
            self.stop(step, fault=True)
            return
        execution = self.session + ':' + step
        if self.patrol is not None and self.patrol.step == step:
            # The '{}' at every stop retires the token in NavigationGate; a reused token never re-arms.
            execution += ':leg%d' % self.patrol.leg
        self.sequence += 1
        value = dict(execution=execution, sequence=self.sequence,
                     deadline=time.monotonic() + min(0.25, backend_left))
        self.lease.publish(self.string_type(data=json.dumps(value, allow_nan=False)))

    def _abandon_local(self):
        local, self.local, self.effect_result = self.local, None, None
        if local['type'] != 'CONDITION':
            # Ask the effects agent to stop capturing/uploading; its late result stays unowned either way.
            self.effect_cancel.publish(self.string_type(data=json.dumps(
                dict(workflow_id=local['workflow_id'], step_id=local['step_id']), separators=(',', ':'))))

    def stop(self, step=None, fault=False):
        self._clear_policy(step)
        if step is None:
            self.stop_teleop()
        if self.patrol is not None and (step is None or self.patrol.step == step):
            # The patrol step is over: its stop effect and its leg end with it.
            self.patrol = None
            self._clear_obstacle()
            if self.local is not None:
                self._abandon_local()
        if self.local is not None and (step is None or self.local['step_id'] == step):
            self._abandon_local()
            if step is not None:
                return  # a WAIT/effect failure never latches the navigation execution
        if step is not None and (self.active is None or self.active['step_id'] != step):
            return
        self.lease.publish(self.string_type(data='{}'))
        if fault:
            self.execution.cancel()
        self.active = None
        self._clear_obstacle()

    def cancel(self, step):
        """Backend CANCEL: zero the motor lease now, then request Nav2 cancellation."""
        self._clear_policy(step)
        if self.patrol is not None and self.patrol.step == step:
            self.patrol = None
            self._clear_obstacle()
            if self.local is not None:
                self._abandon_local()  # standing at an Endpoint: no goal to stop
                return
        if self.local is not None and self.local['step_id'] == step:
            # A sensor read or phrase cannot be interrupted; evidence capture stops; late results are unowned.
            self._abandon_local()
            return
        if self.active is None or self.active['step_id'] != step:
            return
        self.lease.publish(self.string_type(data='{}'))
        self.execution.stop_cleanly()
        self.active = None
        self._clear_obstacle()

    def idle(self):
        return (self.execution.idle() and self.local is None and self.patrol is None
                and self.teleop_session is None)

    def auto_mapping_only_busy(self):
        """True when the only non-idle holder is the reserved AUTO frontier Teleop session.

        Mapping Studio STOP/SAVE/APPLY/ROLLBACK must pass the engine idle gate in that case;
        mapping_operation then clears the lease under the configuration gate.
        """
        return (self.teleop_session == AUTO_MAPPING_SESSION and self.active is None
                and self.local is None and self.patrol is None and self.execution.idle())

    def clear_fault(self):
        """A new Mission may run once the previous Nav2 execution has really ended (motor lease already zeroed)."""
        return self.active is None and self.local is None and self.patrol is None and self.execution.clear_fault()

    def _map(self):
        from robot_agent.configuration import ConfigurationError, LocalMap
        try:
            if self.local_map is None:
                self.local_map = LocalMap()
            else:
                self.local_map.refresh()  # a disk/registry change is a mismatch, never a silent switch
        except ConfigurationError:
            raise Rejected('MAP_MISMATCH') from None
        return self.local_map

    @staticmethod
    def _same_map(identity, local):
        params, (width, height) = local.params, local.raster[:2]
        origin = params['origin']
        return (identity['name'] == Path(local.record['map_name']).stem and origin[2] == 0 and
                (identity['width'], identity['height']) == (width, height) and
                all(abs(a - b) <= MAP_TOLERANCE for a, b in (
                    (identity['resolution'], params['resolution']),
                    (identity['originX'], origin[0]), (identity['originY'], origin[1]))))

    @staticmethod
    def _start_path(local):
        """The opt-in writable START file, or None. Never inside the read-only navigation config or map binds."""
        raw = os.environ.get('HSMIBOT_START_POSE')
        if not raw or not Path(raw).is_absolute():
            return None
        try:
            parent = Path(raw).parent.resolve(strict=True)
            target = parent / Path(raw).name
            for root in (Path(local.nav_root) / 'config', Path(local.map_root)):
                root = root.resolve()
                if target == root or root in target.parents:
                    return None
            if (not parent.is_dir() or not os.access(parent, os.W_OK | os.X_OK) or target.is_symlink() or
                    (target.exists() and not target.is_file())):
                return None
            return target
        except (OSError, RuntimeError):
            return None

    @staticmethod
    def _atomic_write(path, raw, check=None):
        fd, temp = tempfile.mkstemp(prefix='.' + path.name + '.', suffix='.tmp', dir=path.parent)
        try:
            with os.fdopen(fd, 'wb') as handle:
                os.fchmod(handle.fileno(), 0o644)
                handle.write(raw)
                handle.flush()
                os.fsync(handle.fileno())
            if check is not None:
                check(temp)
            os.replace(temp, path)
        except BaseException:
            try:
                os.unlink(temp)
            except OSError:
                pass
            raise
        directory = os.open(path.parent, os.O_RDONLY)
        try:
            os.fsync(directory)
        finally:
            os.close(directory)

    def _save_start(self, target, local, x, y, yaw):
        from robot_agent.start_pose import start_pose
        record = dict(schema_version='1.0', map_name=local.record['map_name'], endpoint_key=SAVED_START_KEY,
                      x=float(x), y=float(y), yaw=float(yaw))
        raw = (json.dumps(record, indent=2, allow_nan=False) + '\n').encode()
        if target.exists():
            self._atomic_write(target.with_name(target.name + '.previous'), target.read_bytes())
        # The same START rules as the launch and LocalizationGuard, checked before the file is replaced.
        self._atomic_write(target, raw, lambda temp: start_pose(temp, local.map_path, local.params))

    def _request_nomotion(self):
        """Best effort: ask AMCL to re-weigh its particles against the current scan without motion,
        now and NOMOTION_BURST - 1 more times from the timer, so a stationary robot can converge."""
        self.nomotion_remaining = NOMOTION_BURST - 1
        self._nomotion_call()

    def _nomotion_tick(self):
        if self.nomotion_remaining > 0:
            self.nomotion_remaining -= 1
            self._nomotion_call()

    def _nomotion_call(self):
        try:
            if self.nomotion is not None and self.nomotion.service_is_ready():
                self.nomotion.call_async(self.empty_type.Request())
        except Exception:
            pass

    def _publish_initial_pose(self, x, y, yaw):
        message = self.pose_type()
        message.header.frame_id = 'map'
        message.header.stamp = self.node.get_clock().now().to_msg()
        position, orientation = message.pose.pose.position, message.pose.pose.orientation
        position.x, position.y, position.z = float(x), float(y), 0.0
        orientation.x, orientation.y = 0.0, 0.0
        orientation.z, orientation.w = math.sin(yaw / 2.0), math.cos(yaw / 2.0)
        covariance = [0.0] * 36
        covariance[0] = covariance[7] = INITIAL_POSE_VARIANCE_XY
        covariance[35] = INITIAL_POSE_VARIANCE_YAW
        message.pose.covariance = covariance
        self.initial_pose.publish(message)
        # The guard also resets on its own /initialpose subscription; drop READY now, not one callback later.
        self.localization.reset()
        self._request_nomotion()
        return message.header.stamp

    def _match_field(self, local):
        from robot_mqtt_gateway.scan_match import MapField
        key = (local.record['yaml_sha256'], local.record['image_sha256'])
        if self.match_field is None or self.match_field[0] != key:
            self.match_field = (key, MapField(local.raster, local.params))
        return self.match_field[1]

    def auto_localize(self):
        """Seed AMCL where the current scan fits the registered map. Like SET_INITIAL_POSE it never moves the
        robot, never writes START and leaves localization UNVERIFIED until the operator confirms."""
        with self.configuration.gate:
            if self.configuration.syncing or self.active is not None or not self.idle():
                raise Rejected('ROBOT_BUSY')
            if not self.mapping.navigation_allowed():
                raise Rejected('MODE_MISMATCH')
            if self.initial_pose is None:
                raise Rejected('NOT_READY')
            local = self._map()
            scan = getattr(self.localization, 'scan_in_base', lambda: None)()
            if scan is None:
                raise Rejected('SCAN_UNAVAILABLE')
            x, y, yaw, score, second = self._match_pose(local, scan)
            self._publish_initial_pose(x, y, yaw)
            print('AUTO_LOCALIZE x=%.3f y=%.3f yaw=%.3f score=%.3f second=%.3f' % (x, y, yaw, score, second),
                  flush=True)
            return 'AUTO_LOCALIZE_PUBLISHED'

    def _match_pose(self, local, scan):
        from robot_mqtt_gateway import scan_match
        from robot_agent.configuration import ConfigurationError
        try:
            match = scan_match.localize(self._match_field(local), scan)
            local.point(match[0], match[1], free=True)
            return match
        except (scan_match.NoMatch, ConfigurationError):
            raise Rejected('AUTO_LOCALIZE_NO_MATCH') from None
        except scan_match.Ambiguous:
            raise Rejected('AUTO_LOCALIZE_AMBIGUOUS') from None
        except TimeoutError:
            raise Rejected('AUTO_LOCALIZE_TIMEOUT') from None
        except ValueError:
            raise Rejected('NOT_READY') from None

    def mission_local_map(self, identity):
        try:
            local = self._map()
        except Rejected:
            raise Rejected('LOCALIZATION_MAP_MISMATCH') from None
        if (local.map_path.stem != identity['key'] or local.record['image_sha256'] != identity['sha256']):
            raise Rejected('LOCALIZATION_MAP_MISMATCH')
        return local

    def check_mission_map(self, identity):
        if (not self.mapping.navigation_allowed() or self.configuration.syncing or self.faulted
                or not self.graph_ready() or not self.idle() or self.initial_pose is None
                or not self.execution.adapter.goal_server_ready()):
            raise Rejected('NAVIGATION_NOT_READY')
        local = self.mission_local_map(identity)
        self.localization.ready()
        if self.localization.config != 'START_POSE_CONFIGURED':
            raise Rejected('LOCALIZATION_START_INVALID')
        if not self.localization.state.active:
            raise Rejected('NAVIGATION_NOT_READY')
        return local

    def prepare_mission_scan(self, identity):
        from copy import copy
        local = copy(self.check_mission_map(identity))
        stamp = self.localization.scan_stamp
        if not self.localization._stamp_fresh(stamp):
            raise Rejected('LOCALIZATION_SENSOR_UNAVAILABLE')
        scan = self.localization.scan_in_base()
        since = stamp.sec + stamp.nanosec / 1e9
        if scan is None or self.localization.stationary_through(since) is None:
            raise Rejected('LOCALIZATION_SENSOR_UNAVAILABLE')
        return local, scan, since

    def mission_pose_sample(self, seeded_at):
        return self.localization.mission_sample(seeded_at, CONFIRM_SIGMA_XY, math.radians(20))

    def confirm_mission_pose(self, local, pose):
        from robot_agent.configuration import ConfigurationError
        try:
            local.point(pose[0], pose[1], free=True)
        except ConfigurationError:
            return False
        return self.localization.confirm_with_limits(CONFIRM_SIGMA_XY, math.radians(20)) == 'LOCALIZATION_CONFIRMED'

    def prepare_alert_location(self, event_at):
        from copy import copy
        if not self.mapping.navigation_allowed() or self.configuration.syncing:
            raise Rejected('MODE_MISMATCH')
        local = copy(self._map())
        pose = self.localization.alert_amcl_pose(CONFIRM_SIGMA_XY, CONFIRM_SIGMA_YAW)
        if pose is not None:
            from robot_agent.configuration import ConfigurationError
            try:
                local.point(pose[0], pose[1], free=True)
                stamp = self.localization.last_pose.header.stamp
                since = min(event_at, stamp.sec + stamp.nanosec / 1e9)
                if self.localization.stationary_through(since) is not None:
                    return local, pose, None, since
            except ConfigurationError:
                pass
        stamp = self.localization.scan_stamp
        if not self.localization._stamp_fresh(stamp):
            raise Rejected('SCAN_UNAVAILABLE')
        scan = self.localization.scan_in_base()
        if scan is None:
            raise Rejected('SCAN_UNAVAILABLE')
        since = min(event_at, stamp.sec + stamp.nanosec / 1e9)
        if self.localization.stationary_through(since) is None:
            raise Rejected('ALERT_POSITION_CHANGED_OR_UNKNOWN')
        return local, None, scan, since

    def finish_alert_location(self, local, pose, source, event_at):
        if not self.mapping.navigation_allowed() or self.configuration.syncing or self._map().record != local.record:
            raise Rejected('MAP_MISMATCH')
        through = self.localization.stationary_through(event_at)
        if through is None:
            raise Rejected('ALERT_POSITION_CHANGED_OR_UNKNOWN')
        from datetime import datetime, timezone
        x, y, yaw = (float(v) for v in pose)
        localized_at = datetime.fromtimestamp(through, timezone.utc).isoformat(timespec='milliseconds')
        return dict(mapKey=local.map_path.stem, mapSha256=local.record['image_sha256'],
                    x=x, y=y, yaw=yaw, source=source, localizedAt=localized_at.replace('+00:00', 'Z'))

    def set_initial_pose(self, params, save_as_start, request_id=None):
        """Publish one /initialpose on the registered map; localization stays UNVERIFIED until confirmed."""
        with self.configuration.gate:
            if self.configuration.syncing or self.active is not None or not self.idle():
                raise Rejected('ROBOT_BUSY')
            if not self.mapping.navigation_allowed():
                raise Rejected('MODE_MISMATCH')  # no AMCL while mapping or switching
            if self.initial_pose is None:
                raise Rejected('NOT_READY')
            local = self._map()
            if not self._same_map(params['map'], local):
                raise Rejected('MAP_MISMATCH')
            x, y, yaw = params['x'], params['y'], params['yaw']
            from robot_agent.configuration import ConfigurationError
            try:
                local.point(x, y, free=True)
            except ConfigurationError:
                raise Rejected('POSE_NOT_FREE') from None
            target, host_save = None, False
            if save_as_start:
                target = self._start_path(local)
                # Without a writable START of its own, the Gateway asks the host Mode Manager (SAVE_START).
                host_save = target is None and self.mapping.start_save_available()
                if target is None and not host_save:
                    raise Rejected('START_POSE_SAVE_UNAVAILABLE')
            self._publish_initial_pose(x, y, yaw)
            if host_save:
                try:
                    self.mapping.enqueue('SAVE_START', dict(x=float(x), y=float(y), yaw=float(yaw)),
                                         request_id or str(uuid.uuid4()))
                except Exception:
                    return 'INITIAL_POSE_PUBLISHED_START_SAVE_FAILED'
                return 'INITIAL_POSE_PUBLISHED_START_SAVE_REQUESTED'
            if target is None:
                return 'INITIAL_POSE_PUBLISHED'
            try:
                self._save_start(target, local, x, y, yaw)
            except Exception:
                return 'INITIAL_POSE_PUBLISHED_START_SAVE_FAILED'
            return 'INITIAL_POSE_PUBLISHED_START_SAVED'

    def confirm_localization(self):
        """The MQTT counterpart of the SetBool confirmation, with the AMCL covariance bound."""
        confirm = getattr(self.localization, 'confirm_with_limits', None)
        if confirm is None:
            raise Rejected('NOT_READY')
        if self.active is not None or not self.idle():
            raise Rejected('ROBOT_BUSY')
        if not self.mapping.navigation_allowed():
            raise Rejected('MODE_MISMATCH')
        code = confirm(CONFIRM_SIGMA_XY, CONFIRM_SIGMA_YAW)
        if code == 'LOCALIZATION_UNCERTAIN':
            self._request_nomotion()
        if code == 'LOCALIZATION_CONFIRMED':
            return code
        raise Rejected(code if code in ('LOCALIZATION_UNCERTAIN', 'LOCALIZATION_EVIDENCE_MISSING') else 'NOT_READY')

    def mapping_operation(self, operation, params, request_id):
        """START/STOP_MAPPING, SAVE/APPLY/ROLLBACK_MAP: only while idle; a host request, never motion."""
        with self.configuration.gate:
            # Auto-mapping holds an internal Teleop lease; release it before STOP/SAVE need idle.
            if operation in ('STOP_MAPPING', 'SAVE_MAP', 'APPLY_MAP', 'ROLLBACK_MAP'):
                self._auto_mapping_suspend = True
                self._stop_auto_mapping()
            if self.configuration.syncing or self.active is not None or not self.idle():
                # Rejected before Mode Manager runs: clear suspend so AUTO can drive again.
                self._auto_mapping_suspend = False
                raise Rejected('ROBOT_BUSY')
            try:
                return self.mapping.request(operation, params, request_id)
            except Exception:
                self._auto_mapping_suspend = False
                raise
            finally:
                # STOP/APPLY/ROLLBACK keep suspend until mode leaves MAPPING; SAVE stays in MAPPING+AUTO.
                if operation == 'SAVE_MAP':
                    self._auto_mapping_suspend = False

    def mapping_tick(self):
        self.mapping.tick(self.node)
        self.auto_mapping_tick()

    def _fail_move(self, error):
        """Queue a MOVE_TO_POINT terminal failure before stop() clears active ownership."""
        active = self.active
        if active is None or self.nav_result is not None:
            return
        self.nav_result = dict(workflow_id=active['workflow_id'], step_id=active['step_id'],
                               status='FAILED', output={}, error=error)

    def poll(self):
        if self.patrol_result is not None:
            result, self.patrol_result = self.patrol_result, None
            return result
        if self.nav_result is not None:
            result, self.nav_result = self.nav_result, None
            return result
        if self.patrol is not None:
            return self._poll_patrol()
        local = self.local
        if local is not None:
            if local['type'] == 'CONDITION':
                seconds = local['params']['duration_seconds']
                if time.monotonic() - self.local_started < seconds:
                    return None
                self.local = None
                return dict(workflow_id=local['workflow_id'], step_id=local['step_id'], status='SUCCEEDED',
                            output=dict(action='WAIT', duration_seconds=seconds, reason='DELAY'), error=None)
            result = self.effect_result
            if result is None:
                return None
            self.local = self.effect_result = None
            return result
        if self.obstacle is not None and self.obstacle.wait_until is not None and self.active is not None:
            if time.monotonic() < self.obstacle.wait_until:
                return None
            active = self.active
            if self._retry_blocked_goal():
                return None
            error = self._navigation_error(False)
            keep_fault = error == full_protocol.STUCK_NO_ESCAPE
            self.stop(fault=keep_fault)
            if not keep_fault:
                self.execution.clear_fault()
            return dict(workflow_id=active['workflow_id'], step_id=active['step_id'], status='FAILED',
                        output={}, error=error)
        done, result = self.execution.poll()
        if not done or self.active is None:
            return None
        active = self.active
        success = result is not None and result.success
        timed_out = result is not None and getattr(result, 'timed_out', False)
        if success:
            self.stop(fault=False)
            return dict(workflow_id=active['workflow_id'], step_id=active['step_id'], status='SUCCEEDED',
                        output={'action': 'MOVE_TO_POINT'}, error=None)
        # Temporary obstacle: wait then retry the same goal before a semantic failure.
        if self.obstacle is not None and self.obstacle.retries_left > 0 and not timed_out:
            self._begin_blocked_wait()
            return None
        error = self._navigation_error(bool(timed_out))
        keep_fault = error == full_protocol.STUCK_NO_ESCAPE
        # Stop before publishing either terminal outcome; PATH_BLOCKED clears the latch so BE can DOCK.
        self.stop(fault=keep_fault or result is None)
        if not keep_fault:
            self.execution.clear_fault()
        return dict(workflow_id=active['workflow_id'], step_id=active['step_id'],
                    status='FAILED', output={}, error=error)

    def close(self):
        self.stop_teleop()
        self.stop(fault=True)
        try:
            self.localization.close()
        finally:
            try:
                self.execution.close()
            finally:
                self.mapping.close()
