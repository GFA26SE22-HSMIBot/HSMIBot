"""Existing Agent String request/result interface; no other command interface."""

from robot_mqtt_gateway.protocol import canonical


class RosBridge:
    def __init__(self, node, string_type):
        self.node, self.string_type = node, string_type
        self.publisher = node.create_publisher(string_type, '/robot_agent/step_request', 10)

    @staticmethod
    def identity(info, name):
        return info.node_name == name and info.node_namespace == '/'

    def ready(self):
        """Additional fail-closed graph check; authenticated DDS enrollment is external."""
        try:
            nodes = self.node.get_node_names_and_namespaces()
            expected = {('robot_agent_wait_only_test', '/'), ('robot_mqtt_gateway', '/')}
            if len(nodes) != 2 or set(nodes) != expected:
                return False
            requests = self.node.get_subscriptions_info_by_topic('/robot_agent/step_request')
            results = self.node.get_publishers_info_by_topic('/robot_agent/step_result')
            issuers = self.node.get_publishers_info_by_topic('/robot_agent/step_request')
            if (len(requests) != 1 or len(results) != 1 or len(issuers) != 1 or
                    not self.identity(requests[0], 'robot_agent_wait_only_test') or
                    not self.identity(results[0], 'robot_agent_wait_only_test') or
                    not self.identity(issuers[0], 'robot_mqtt_gateway')):
                return False
            return not (self.node.get_publishers_info_by_topic('/cmd_vel') or
                        self.node.get_subscriptions_info_by_topic('/cmd_vel'))
        except Exception:
            return False

    def dispatch(self, value):
        if not self.ready():
            raise RuntimeError('ROS_GRAPH_ISOLATION_UNVERIFIED')
        self.publisher.publish(self.string_type(data=canonical(value)))
