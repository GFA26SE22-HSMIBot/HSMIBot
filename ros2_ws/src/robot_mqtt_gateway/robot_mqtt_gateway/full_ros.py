"""One Gateway/Agent process owns navigation; DDS carries only a motor lease.

Graph checks are admission checks, not authentication. Enroll only trusted ROS
participants in this robot's DDS domain (or enforce SROS2 externally).
"""

import json
import time
import uuid

from robot_agent.full_navigation import NavigationExecution


def owner(node, topic, name, subscriptions=False):
    method = node.get_subscriptions_info_by_topic if subscriptions else node.get_publishers_info_by_topic
    found = method(topic)
    return len(found) == 1 and found[0].node_name == name and found[0].node_namespace == '/'


class FullRos:
    def __init__(self, node, string_type, adapter):
        self.node, self.string_type = node, string_type
        self.execution = NavigationExecution(adapter)
        self.active = None
        self.sequence = 0
        self.session = uuid.uuid4().hex
        self.status = {}
        self.lease = node.create_publisher(string_type, '/full/execution_lease', 1)
        self.subscription = node.create_subscription(string_type, '/full/motor_status', self._status, 1)

    @property
    def faulted(self):
        return self.execution.faulted

    def _status(self, msg):
        try:
            value = json.loads(msg.data)
            if (set(value) != {'deadline', 'execution', 'faulted', 'graph_ready'} or
                    type(value['deadline']) not in (int, float) or
                    not time.monotonic() < value['deadline'] <= time.monotonic() + 0.3 or
                    type(value['faulted']) is not bool or type(value['graph_ready']) is not bool):
                raise ValueError()
            self.status = value
        except (ValueError, TypeError):
            self.status = {}

    def ready(self):
        return not self.faulted and self.graph_ready()

    def graph_ready(self):
        try:
            nodes = self.node.get_node_names_and_namespaces()
            for name in ('robot_mqtt_gateway_full', 'robot_agent_nav2_adapter',
                         'minimal_motor_bridge', 'ros_robot_controller'):
                if nodes.count((name, '/')) != 1:
                    return False
            if any(name in ('robot_mqtt_gateway', 'robot_agent', 'robot_agent_node',
                            'robot_agent_wait_only_test', 'odom_publisher', 'controller')
                   for name, _namespace in nodes):
                return False
            if (self.node.get_publishers_info_by_topic('/robot_agent/step_request') or
                    self.node.get_subscriptions_info_by_topic('/robot_agent/step_request')):
                return False
            checks = (
                ('/full/execution_lease', 'robot_mqtt_gateway_full', False),
                ('/full/execution_lease', 'minimal_motor_bridge', True),
                ('/full/cmd_vel_smoothed', 'velocity_smoother', False),
                ('/full/set_motor', 'minimal_motor_bridge', False),
                ('/full/set_motor', 'ros_robot_controller', True),
                ('/full/motor_status', 'minimal_motor_bridge', False),
                ('/full/navigate_to_pose/_action/status', 'bt_navigator', False),
            )
            if not all(owner(self.node, *check) for check in checks):
                return False
            # Humble's behavior_server has one publisher per behavior plugin; identity matters, not count.
            velocity_sources = self.node.get_publishers_info_by_topic('/full/cmd_vel_nav')
            if ({(v.node_name, v.node_namespace) for v in velocity_sources} !=
                    {('controller_server', '/'), ('behavior_server', '/')} or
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
            return (self.status.get('faulted') is False and
                    self.status.get('graph_ready') is True and
                    time.monotonic() < self.status.get('deadline', 0))
        except Exception:
            return False

    def dispatch(self, value):
        if not self.ready() or self.active is not None:
            raise RuntimeError('FULL_ADMISSION_FAILED')
        self.active = value
        self.execution.start(value['params'])

    def renew(self, step, backend_left):
        if self.active is None or self.active['step_id'] != step or not self.ready():
            self.stop(step, fault=True)
            return
        if not self.execution.adapter.has_active_goal():
            # Server discovery / pending acceptance grants no motor authority.
            return
        self.sequence += 1
        value = dict(execution=self.session + ':' + step, sequence=self.sequence,
                     deadline=time.monotonic() + min(0.25, backend_left))
        self.lease.publish(self.string_type(data=json.dumps(value, allow_nan=False)))

    def stop(self, step=None, fault=False):
        if step is not None and (self.active is None or self.active['step_id'] != step):
            return
        self.lease.publish(self.string_type(data='{}'))
        if fault:
            self.execution.cancel()
        self.active = None

    def cancel(self, step):
        """Backend CANCEL: zero the motor lease now, then request Nav2 cancellation."""
        if self.active is None or self.active['step_id'] != step:
            return
        self.lease.publish(self.string_type(data='{}'))
        self.execution.stop_cleanly()
        self.active = None

    def idle(self):
        return self.execution.idle()

    def poll(self):
        done, result = self.execution.poll()
        if not done or self.active is None:
            return None
        active = self.active
        # Stop before publishing either terminal outcome, including success.
        self.stop(fault=result is None or not result.success)
        success = result is not None and result.success
        return dict(workflow_id=active['workflow_id'], step_id=active['step_id'],
                    status='SUCCEEDED' if success else 'FAILED',
                    output={'action': 'MOVE_TO_POINT'} if success else {},
                    error=None if success else 'NAV2_EXECUTION_FAILED')

    def close(self):
        self.stop(fault=True)
        self.execution.close()
