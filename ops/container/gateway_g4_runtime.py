"""Explicit G4 child: real Gateway plus the existing SB02C WAIT-only Agent."""

import os
from pathlib import Path
import re
import sys
import time

from gateway_g4_policy import AgentReadiness, G4Session, G4Store, wait_error
from gateway_staging import diagnostic


def agent_type():
    # Called only at the explicitly authorized runtime boundary.
    from robot_agent.wait_only_test_node import WaitOnlyTestAgentNode

    class G4Agent(WaitOnlyTestAgentNode):
        def __init__(self, store):
            self.g4_store = store
            super().__init__()

        def _admission_error(self, payload, request):
            return (super()._admission_error(payload, request) or
                    wait_error(payload, self.g4_store.authorization) or
                    self.g4_store.claim_agent_execution(payload))

    return G4Agent


def graph_ready(agent, gateway):
    from robot_agent.isolated_wait import WaitOnlyTestStep
    bridge = gateway.realtime
    if bridge is None or gateway.realtime_failure:
        return False
    registry = agent._dispatcher._registry
    return (registry.supported_step_types() == ['CONDITION'] and
        isinstance(registry.get('CONDITION'), WaitOnlyTestStep) and
        sorted(gateway.get_node_names()) == ['robot_agent_wait_only_test', 'robot_gateway'] and
        bridge.step_publisher.get_subscription_count() == 1 and
        agent._request_subscription.get_publisher_count() == 1 and
        agent._result_publisher.get_subscription_count() == 1 and
        gateway.subscription.get_publisher_count() == 1 and
        bridge.cancel_publisher.get_subscription_count() == 1 and
        agent._cancel_subscription.get_publisher_count() == 1 and
        agent._cancel_result_publisher.get_subscription_count() == 1)


def cleanup_owned(readiness, executor, agent, gateway, store, ros):
    """Disarm first; attempt every owned close and report incomplete cleanup."""
    readiness.confirm(False)
    actions = []
    if executor is not None:
        actions.append(lambda: executor.shutdown(timeout_sec=2))
    for node in (agent, gateway):
        if node is not None:
            actions.extend((node.close, node.destroy_node))
    if store is not None:
        actions.append(store.close)
    actions.append(lambda: ros.shutdown() if ros.ok() else None)
    failed = False
    for close in actions:
        try:
            close()
        except Exception as exc:
            diagnostic('G4_CLEANUP_FAILED', exc)
            failed = True
    if failed:
        raise RuntimeError('G4_CLEANUP_UNCONFIRMED')


def run_bundle(bundle):
    # Defense in depth: revalidate the sealed authorization/config before ROS init.
    import gateway_staging as staging
    from robot_gateway.config import Config
    from robot_gateway.realtime_protocol import canonical, epoch
    staging.require(isinstance(bundle, dict) and set(bundle) == {'config', 'authorization', 'config_text'})
    mapping, authorization = bundle['config'], bundle['authorization']
    staging.require(authorization['profile'] == 'G4_WAIT_1S_ONLY')
    staging.require(staging.production_helpers()['_gateway_mapping'](bundle['config_text']) == mapping)
    staging.validate_policy(mapping, authorization, bundle['config_text'].encode('utf-8'),
                            os.environ, time.time(), epoch)
    config = Config(**mapping)
    agent_root = staging.PREFIX / 'g4-agent'
    sys.path.insert(0, str(agent_root))
    from robot_agent import wait_only_test_node
    staging.require(Path(wait_only_test_node.__file__).resolve().is_relative_to(agent_root))
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from robot_gateway.node import GatewayNode
    from robot_gateway.ros_bridge import RealtimeBridge

    readiness = AgentReadiness(authorization)
    store = agent = gateway = executor = None

    class G4Bridge(RealtimeBridge):
        def create_store(self, config):
            return store

        def create_session(self, *args, **kwargs):
            return G4Session(*args, **kwargs)

    class G4Gateway(GatewayNode):
        def create_realtime(self, config, transport):
            return G4Bridge(self, config, transport)

    try:
        rclpy.init(args=[])
        store = G4Store(config, authorization, readiness)
        agent = agent_type()(store)
        gateway = G4Gateway(config)
        if gateway.realtime is None or gateway.realtime_failure:
            raise RuntimeError('G4_GATEWAY_INITIALIZATION_FAILED')
        executor = SingleThreadedExecutor()
        executor.add_node(agent)
        executor.add_node(gateway)
        last = None
        while rclpy.ok():
            matched = graph_ready(agent, gateway)
            readiness.confirm(matched)
            ready = readiness.ready()
            if ready != last:
                # Bounded to transitions. The generic Gateway rate limiter must
                # not suppress the initial false -> true readiness evidence.
                gateway.get_logger().info(canonical(dict(event='g4_agent_readiness', ready=ready,
                    run_id=authorization['run_id'], workflow_id=authorization['workflow_id'],
                    step_id=authorization['step_id'])))
                last = ready
            executor.spin_once(timeout_sec=0.1)
            if time.time() >= readiness.expiry or time.monotonic() >= readiness.deadline:
                return 124
    except KeyboardInterrupt:
        return 130
    except Exception as exc:
        diagnostic('G4_EXECUTION_FAILED', exc)
        raise
    finally:
        # Parent supervision still bounds/reaps this process if a close stalls.
        cleanup_owned(readiness, executor, agent, gateway, store, rclpy)


def main(argv):
    if len(argv) != 2 or argv[0] != '--bundle' or re.fullmatch(r'/proc/self/fd/[0-9]+', argv[1]) is None:
        raise ValueError('G4_ARGUMENTS_REJECTED')
    from robot_gateway.realtime_protocol import loads
    with open(argv[1], encoding='utf-8') as stream:
        raw = stream.read(262145)
    return run_bundle(loads(raw, limit=262144))


def cli(argv):
    try:
        return main(argv)
    except Exception as exc:
        diagnostic('G4_RUNTIME_FAILED', exc, code=70)
        return 70


if __name__ == '__main__':
    sys.exit(cli(sys.argv[1:]))
