"""Loopback WSS and isolated synthetic ROS only. No robot_agent imports."""
import asyncio
from dataclasses import replace
import base64
import hashlib
import json
import os
import time
import zlib

import pytest
from websockets.exceptions import ConnectionClosed

from map_helpers import grid,map_config
from mock_realtime_backend import MockRealtimeBackend,wait_until
from robot_gateway.map_extension import MapExtension
from robot_gateway.map_protocol import TYPES,validate as map_validate
from robot_gateway.realtime_protocol import canonical,envelope,utc_timestamp,validate
from realtime_helpers import result,rt_config
from test_realtime_wss import Harness,wss_certificate


class MapBackend(MockRealtimeBackend):
    """In-memory mock, not evidence of production Backend persistence."""
    def __init__(self,*args):
        super().__init__(*args)
        self.map_messages=[]
        self.map_chunks={}
        self.map_metadata=None
        self.committed_map=None
        self.drop_map_ack_once=False

    async def handler(self,ws):
        self.connections+=1
        session='session-'+str(self.connections)
        try:
            hello=validate(json.loads(await ws.recv()))
            await ws.send(canonical(envelope(self.config,'connection.established',dict(
                protocol_version=1,authenticated_robot_id=self.config.robot_id,
                heartbeat_interval_seconds=self.config.realtime_heartbeat_interval,
                presence_timeout_seconds=self.config.realtime_heartbeat_interval*4,
                token_expires_at=utc_timestamp(time.time()+3600),resume_required=True),
                session_id=session,correlation_id=hello['message_id'])))
            resume=validate(json.loads(await ws.recv()));stream=resume['payload']['stream_id']
            cursor=self.cursors.get(stream,0)
            await ws.send(canonical(envelope(self.config,'resume.accepted',dict(
                stream_id=stream,backend_committed_through_seq=cursor,replay_from_seq=cursor+1,
                allow_new_steps=True),session_id=session,correlation_id=resume['message_id'])))
            self.connection,self.session=ws,session
            if 'map_zone_v1' in hello['payload']['capabilities']:
                await ws.send(canonical(envelope(self.config,'map.integration.ready',dict(
                    schema_version=1,extension='map_zone_v1',retained_snapshot_hash=self.committed_map),session_id=session)))
            async for raw in ws:
                msg=json.loads(raw)
                (map_validate if msg['type'] in TYPES else validate)(msg)
                self.messages.append(msg)
                if msg['type']=='robot.heartbeat':
                    await ws.send(canonical(envelope(self.config,'ack',dict(acked_message_id=msg['message_id'],
                        stage='PERSISTED'),session_id=session,correlation_id=msg['message_id'])))
                elif msg['seq'] is not None:
                    self.events.setdefault(msg['message_id'],msg)
                    self.cursors[stream]=msg['seq']
                    await ws.send(canonical(envelope(self.config,'ack',dict(acked_message_id=msg['message_id'],
                        stage='PERSISTED',stream_id=stream,seq=msg['seq']),session_id=session,correlation_id=msg['message_id'])))
                elif msg['type'] in ('map.metadata','map.snapshot.chunk','map.snapshot.available'):
                    self.map_messages.append(msg)
                    body=msg['payload']
                    if msg['type']=='map.metadata':self.map_metadata=body
                    if msg['type']=='map.snapshot.chunk':self.map_chunks[(body['transfer_id'],body['index'])]=base64.b64decode(body['data_base64'],validate=True)
                    if msg['type']=='map.snapshot.available':
                        data=b''.join(self.map_chunks[(body['transfer_id'],i)] for i in range(body['chunk_count']))
                        assert hashlib.sha256(data).hexdigest()==body['compressed_sha256']
                        assert len(zlib.decompress(data))==self.map_metadata['cell_count']
                        self.committed_map=body['snapshot_hash']
                    if self.drop_map_ack_once:
                        self.drop_map_ack_once=False
                        continue
                    await ws.send(canonical(envelope(self.config,'map.integration.ack',dict(
                        schema_version=1,acked_message_id=msg['message_id']),session_id=session,correlation_id=msg['message_id'])))
        except ConnectionClosed:pass
        except Exception as exc:self.errors.append(type(exc).__name__)
        finally:
            if self.connection is ws:self.connection=None


@pytest.fixture
def map_backend(config,tmp_path,wss_certificate):
    cfg=map_config(config,tmp_path,map_transport_interval=0.05)
    server=MapBackend(cfg,*wss_certificate).start()
    cfg=replace(cfg,realtime_url=f'wss://localhost:{server.port}/api/v1/robot/realtime',
                realtime_ca_file=str(wss_certificate[0]))
    try:yield cfg,server
    finally:server.close()


def test_real_wss_priority_ack_loss_and_resume(map_backend):
    cfg,server=map_backend;h=Harness(cfg);extension=MapExtension(cfg)
    h.session.extension=extension
    extension.offer_grid(grid());wait_until(lambda:extension.map_seen)
    server.drop_map_ack_once=True
    for i in range(3):h.store.ingest_ros('step.result',canonical(result(step='step-'+str(i))))
    h.start()
    try:
        wait_until(lambda:server.committed_map is not None)
        assert not server.errors
        assert [m['type'] for m in server.messages[:3]]!=['map.metadata']*3
        map_index=next(i for i,m in enumerate(server.messages) if m['type']=='map.metadata')
        assert sum(m['type']=='step.result' for m in server.messages[:map_index])==3
        metadata=[m for m in server.map_messages if m['type']=='map.metadata']
        assert len(metadata)==2 and metadata[0]['message_id']==metadata[1]['message_id']
        assert metadata[0]['timestamp']==metadata[1]['timestamp']
        assert h.store.db.execute('SELECT count(*) FROM outbox').fetchone()[0]==3
        count=len(server.map_messages);server.drop()
        wait_until(lambda:h.session.connections>=2 and extension.ready)
        time.sleep(0.15)
        assert len(server.map_messages)==count
    finally:h.close();extension.close()


def test_m4_backend_without_extension_opt_in(config,tmp_path,wss_certificate):
    cfg=map_config(config,tmp_path)
    server=MockRealtimeBackend(cfg,*wss_certificate).start()
    cfg=replace(cfg,realtime_url=f'wss://localhost:{server.port}/api/v1/robot/realtime',realtime_ca_file=str(wss_certificate[0]))
    h=Harness(cfg);extension=MapExtension(cfg);h.session.extension=extension
    extension.offer_grid(grid());h.store.ingest_ros('step.result',canonical(result()))
    h.start()
    try:
        wait_until(lambda:len(server.events)==1)
        assert not extension.ready and not any(m['type'] in TYPES for m in server.messages)
        assert not server.errors
    finally:h.close();extension.close();server.close()


@pytest.mark.skipif(os.environ.get('ROBOT_GATEWAY_ISOLATED_TEST')!='1',reason='requires isolated ROS opt-in')
def test_isolated_ros_map_tf_path_and_stale_state(map_backend):
    assert os.environ.get('ROS_DOMAIN_ID')=='199' and os.environ.get('ROS_LOCALHOST_ONLY')=='1'
    import rclpy
    from rclpy.node import Node
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
    from nav_msgs.msg import OccupancyGrid,Path
    from geometry_msgs.msg import TransformStamped,PoseStamped
    from tf2_ros import TransformBroadcaster
    from robot_gateway.node import GatewayNode
    cfg,server=map_backend
    cfg=replace(cfg,commands_enabled=False,map_tf_max_age=0.5)
    rclpy.init();fake=Node('m5_synthetic_sources');gateway=GatewayNode(cfg)
    executor=SingleThreadedExecutor();executor.add_node(fake);executor.add_node(gateway)
    qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
    maps=fake.create_publisher(OccupancyGrid,'/map',qos)
    paths=fake.create_publisher(Path,'/plan',1);broadcaster=TransformBroadcaster(fake)
    def spin(predicate,tf=None,timeout=5):
        deadline=time.monotonic()+timeout
        while not predicate() and time.monotonic()<deadline:
            if tf is not None:
                tf.header.stamp=fake.get_clock().now().to_msg();broadcaster.sendTransform(tf)
            executor.spin_once(timeout_sec=0.01)
        assert predicate()
    try:
        assert gateway.realtime.maps is not None
        ext=gateway.realtime.maps.extension
        spin(lambda:maps.get_subscription_count()==1 and paths.get_subscription_count()==1)
        g=OccupancyGrid();g.header.frame_id='map';g.header.stamp=fake.get_clock().now().to_msg()
        g.info.width=g.info.height=2;g.info.resolution=0.5;g.info.origin.orientation.w=1.;g.data=[-1,0,50,100]
        maps.publish(g);spin(lambda:ext.map_seen)
        p=Path();p.header.frame_id='map';p.header.stamp=fake.get_clock().now().to_msg()
        item=PoseStamped();item.header=p.header;item.pose.orientation.w=1.;item.pose.position.x=2.;p.poses=[item]
        paths.publish(p)
        tf=TransformStamped();tf.header.frame_id='map';tf.child_frame_id='base_footprint';tf.transform.rotation.w=1.;tf.transform.translation.x=1.
        spin(lambda:any(m['type']=='robot.pose' and m['payload']['status']=='LIVE' for m in server.messages),tf)
        spin(lambda:any(m['type']=='navigation.path' and m['payload']['status']=='LIVE' for m in server.messages),tf)
        spin(lambda:server.committed_map is not None,tf)
        spin(lambda:ext.latest['robot.pose']['status']=='UNAVAILABLE',timeout=3)
        assert ext.latest['robot.pose']['pose'] is None
        assert gateway.count_subscribers('/robot_agent/step_result')==1
        assert not gateway.realtime.session.config.commands_enabled
        assert not server.errors
    finally:
        executor.shutdown();gateway.close();gateway.destroy_node();fake.destroy_node();rclpy.shutdown()
