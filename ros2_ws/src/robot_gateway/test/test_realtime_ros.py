"""Real WSS + isolated ROS Fake Agent. Never imports robot_agent or hardware."""

import json
import os
import time

import pytest

from mock_realtime_backend import wait_until
from realtime_helpers import command, result
from test_realtime_wss import backend, wss_certificate

pytestmark = pytest.mark.skipif(os.environ.get('ROBOT_GATEWAY_ISOLATED_TEST') != '1',
                               reason='requires explicit isolated ROS environment')


@pytest.fixture
def ros_nodes(backend):
    assert os.environ.get('ROS_DOMAIN_ID') == '199'
    assert os.environ.get('ROS_LOCALHOST_ONLY') == '1'
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from std_msgs.msg import String
    from robot_gateway.node import GatewayNode
    cfg, server = backend
    rclpy.init()
    fake = Node('m4_fake_agent')
    requests, cancellations = [], []
    fake.create_subscription(String, '/robot_agent/step_request',
                             lambda msg: requests.append(json.loads(msg.data)), 10)
    fake.create_subscription(String, '/robot_agent/cancel_request',
                             lambda msg: cancellations.append(json.loads(msg.data)), 10)
    results = fake.create_publisher(String, '/robot_agent/step_result', 10)
    cancel_results = fake.create_publisher(String, '/robot_agent/cancel_result', 10)
    zones = fake.create_publisher(String, '/robot_agent/current_zone', 10)
    gateway = GatewayNode(cfg)
    executor = SingleThreadedExecutor()
    executor.add_node(gateway)
    executor.add_node(fake)

    def spin(predicate, timeout=5):
        deadline = time.monotonic()+timeout
        while (predicate is None or not predicate()) and time.monotonic()<deadline:
            executor.spin_once(timeout_sec=0.01)
        if predicate is not None:
            assert predicate()

    try:
        assert gateway.realtime is not None
        spin(lambda: gateway.realtime.session.ready and results.get_subscription_count()==1
             and gateway.realtime.step_publisher.get_subscription_count()==1)
        yield cfg, server, gateway, fake, requests, cancellations, results, cancel_results, zones, spin
    finally:
        executor.shutdown()
        gateway.close()
        gateway.destroy_node()
        fake.destroy_node()
        rclpy.shutdown()


@pytest.mark.parametrize('status', ['SUCCEEDED','FAILED','CANCELED'])
def test_dispatch_and_original_result(ros_nodes, status):
    from std_msgs.msg import String
    cfg, server, gateway, fake, requests, cancellations, results, cancel_results, zones, spin = ros_nodes
    msg = command(cfg)
    server.send(msg)
    spin(lambda: len(requests)==1)
    assert requests[0] == msg['payload']
    original = result(status=status, error='synthetic failure' if status=='FAILED' else None)
    results.publish(String(data=json.dumps(original)))
    spin(lambda: any(m['type']=='step.result' for m in server.events.values()))
    forwarded = next(m for m in server.events.values() if m['type']=='step.result')
    assert forwarded['payload'] == original
    assert forwarded['correlation_id'] == msg['message_id']
    assert gateway.ingestor.rejected == 0
    assert gateway.store.summary() == {'ORPHANS':0}
    assert results.get_subscription_count() == 1
    assert not cancellations
    assert gateway.realtime.store.get_command(msg['message_id'])['state']=='RESULT_OBSERVED'


def test_cancel_then_terminal_result_and_reconnect(ros_nodes):
    from std_msgs.msg import String
    cfg, server, gateway, fake, requests, cancellations, results, cancel_results, zones, spin = ros_nodes
    parent = command(cfg)
    server.send(parent)
    spin(lambda: len(requests)==1 and gateway.realtime.store.get_command(parent['message_id'])['state']=='PUBLISHED')
    cancel = command(cfg,ident='cancel-1',kind='step.cancel',parent=parent['message_id'])
    server.send(cancel)
    spin(lambda: len(cancellations)==1)
    assert cancellations[0] == {'workflow_id':'run-1','step_id':'step-1'}
    payload = dict(workflow_id='run-1',step_id='step-1',success=True,message='Cancellation requested',data={})
    cancel_results.publish(String(data=json.dumps(payload)))
    spin(lambda: any(m['type']=='cancel.result' for m in server.events.values()))
    assert gateway.realtime.store.get_command(parent['message_id'])['state']=='PUBLISHED'
    results.publish(String(data=json.dumps(result(status='CANCELED'))))
    spin(lambda: gateway.realtime.store.get_command(parent['message_id'])['state']=='RESULT_OBSERVED')
    old_connections = gateway.realtime.session.connections
    server.drop()
    spin(lambda: gateway.realtime.session.connections>old_connections and gateway.realtime.session.ready)
    server.send(parent)
    server.send(cancel)
    spin(None, timeout=0.2)
    assert len(requests)==1 and len(cancellations)==1


def test_notify_rejected_and_zone_coalesced(ros_nodes):
    from std_msgs.msg import String
    cfg, server, gateway, fake, requests, cancellations, results, cancel_results, zones, spin = ros_nodes
    msg = command(cfg,type='NOTIFY',action='PUSH_ALERT',params={})
    server.send(msg)
    spin(lambda: gateway.realtime.store.get_command(msg['message_id']) is not None)
    assert gateway.realtime.store.get_command(msg['message_id'])['error']=='BACKEND_OWNED_ACTION'
    assert not requests and not cancellations
    spin(lambda: zones.get_subscription_count()==1)
    for x in range(100):
        zones.publish(String(data=json.dumps(dict(map_id='map',zone_id=None,zone_name=None,x=x,y=0))))
    spin(lambda: any(m['type']=='zone.current' and m['payload']['x']==99 for m in server.messages))
    assert gateway.realtime.store.db.execute('SELECT count(*) FROM telemetry').fetchone()[0]==1
    assert not gateway.realtime.fault.is_set()
