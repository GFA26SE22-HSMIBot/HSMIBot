"""Opt-in, test-only Agent entrypoint. Never selected by normal Agent startup."""

import rclpy

from robot_agent.isolated_wait import WaitOnlyTestStep, admission_error, decode_request
from robot_agent.registry import StepRegistry
from robot_agent.request_pipeline import AgentRequestPipeline


class WaitOnlyTestAgentNode(AgentRequestPipeline):
    """Real Agent pipeline with only one bounded, non-motion handler registered."""

    def __init__(self):
        super().__init__('robot_agent_wait_only_test')
        registry = StepRegistry()
        registry.register(WaitOnlyTestStep())
        self._initialize_request_pipeline(registry)
        self.get_logger().info('TEST ONLY: CONDITION/WAIT, integer duration 1; no optional adapters')

    def _decode_request(self, raw):
        return decode_request(raw)

    def _admission_error(self, payload, request):
        if set(payload) - {'workflow_id', 'step_id', 'type', 'action', 'params'}:
            return 'ISOLATED_WAIT_PAYLOAD_FIELDS_REJECTED'
        return admission_error(request)

    def close(self):
        self._worker.shutdown(wait=True, cancel_futures=True)


def main(args=None):
    """Requires explicit selection of robot_agent_wait_only_test_node."""
    rclpy.init(args=args)
    node = None
    try:
        node = WaitOnlyTestAgentNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
