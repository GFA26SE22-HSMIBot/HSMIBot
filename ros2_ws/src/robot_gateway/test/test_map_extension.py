import base64
from dataclasses import replace
import json
import time
import zlib

import pytest
from jsonschema import Draft202012Validator

from map_helpers import extension_message,grid,map_config,planned,transform
from mock_realtime_backend import wait_until
from robot_gateway.map_extension import MapExtension
from robot_gateway.map_protocol import SCHEMA,validate
from robot_gateway.realtime_protocol import ProtocolError,validate as m4_validate


def ready(ext,retained=None):
    msg=extension_message(ext.config,'map.integration.ready',dict(schema_version=1,
        extension='map_zone_v1',retained_snapshot_hash=retained))
    assert ext.decode(json.dumps(msg),'session-1')


def ack(ext,msg):
    ext.receive(extension_message(ext.config,'map.integration.ack',dict(schema_version=1,
        acked_message_id=msg['message_id']),correlation=msg['message_id']))


def test_schema_and_feature_defaults(config):
    Draft202012Validator.check_schema(SCHEMA)
    assert not config.map_telemetry_enabled and not config.catalog_sync_enabled
    with pytest.raises(ValueError):replace(config,map_telemetry_enabled=True)
    with pytest.raises(ValueError):replace(config,catalog_sync_enabled=True)


def test_map_transfer_opt_in_ack_identity_and_restart(config,tmp_path):
    cfg=map_config(config,tmp_path);ext=MapExtension(cfg)
    try:
        ext.offer_grid(grid());wait_until(lambda:ext.map_seen)
        assert ext.poll('session-1',0) is None
        ready(ext)
        metadata=ext.poll('session-1',0);validate(metadata)
        assert metadata['type']=='map.metadata'
        retry=ext.poll('session-1',1)
        assert retry==metadata
        ack(ext,metadata)
        chunk=ext.poll('session-1',2);ack(ext,chunk)
        assert zlib.decompress(base64.b64decode(chunk['payload']['data_base64']))==bytes([255,0,50,100])
        complete=ext.poll('session-1',3)
        assert complete['type']=='map.snapshot.available';ack(ext,complete)
        ext.disconnect();ready(ext,metadata['payload']['snapshot_hash'])
        assert ext.poll('session-1',4) is None
        ext.close();ext=MapExtension(cfg)
        assert not ext.map_seen and ext.snapshot.metadata==metadata['payload']
        ready(ext)
        first=ext.poll('session-1',0)
        assert first['message_id']==metadata['message_id'] and first['timestamp']==metadata['timestamp']
        with pytest.raises(ProtocolError):m4_validate(first)  # old schema unmodified
    finally:ext.close()


def test_pose_tf_failure_path_stale_and_version_reset(config,tmp_path):
    cfg=map_config(config,tmp_path);ext=MapExtension(cfg)
    try:
        ext.observe_transform(None,100,'TF_UNAVAILABLE')
        assert ext.latest['robot.pose']['status']=='UNAVAILABLE'
        ext.offer_grid(grid());wait_until(lambda:ext.map_seen)
        ext.offer_path(planned());wait_until(lambda:ext.path_value is not None)
        ext.observe_transform(transform(),100)
        assert ext.latest['navigation.path']['status']=='LIVE'
        assert len(ext.trail.points)==1
        ext.observe_transform(transform(),103)
        assert ext.latest['robot.pose']['pose'] is None
        ext.observe_transform(None,106,'TF_UNAVAILABLE')
        assert ext.latest['navigation.path']['status']=='STALE'
        old=ext.snapshot.metadata['snapshot_hash']
        ext.next_grid=0;ext.offer_grid(grid(data=[0,0,0,0]))
        wait_until(lambda:ext.snapshot.metadata['snapshot_hash']!=old)
        assert not ext.trail.points and ext.path_value is None
    finally:ext.close()


def test_coalescing_queue_limits_and_bad_session(config,tmp_path):
    cfg=map_config(config,tmp_path,map_snapshot_interval=1.0);ext=MapExtension(cfg)
    try:
        for i in range(100):ext.offer_grid(grid(data=[i%100,0,0,0]))
        wait_until(lambda:ext.map_seen and ext.processed_generation==ext.generation)
        assert ext.grid is None and len(ext.stages)==0
        for i in range(100):ext.observe_transform(transform(t=100+i/2,x=float(i)),100+i/2)
        assert len(ext.latest)==4 and len(ext.trail.points)<=128
        message=extension_message(cfg,'map.integration.ready',dict(schema_version=1,
            extension='map_zone_v1',retained_snapshot_hash=None))
        assert ext.decode(json.dumps(message),'wrong-session')
        assert not ext.ready
        ready(ext)
        for _ in range(5):
            ext.receive(extension_message(cfg,'map.integration.ack',dict(schema_version=1,acked_message_id='unknown'),correlation='unknown'))
    except ProtocolError:
        assert ext.ready  # M5 error cannot disarm M4 session/command state
    finally:ext.close()


def test_retry_budget_does_not_reconnect_m4(config,tmp_path):
    ext=MapExtension(map_config(config,tmp_path))
    try:
        ext.offer_grid(grid());wait_until(lambda:ext.map_seen);ready(ext)
        for t in range(5):ext.poll('session-1',float(t))
        assert ext.error=='MAP_TRANSFER_ACK_TIMEOUT' and ext.ready
        assert ext.pending is None
    finally:ext.close()


def test_multichunk_snapshot_is_bounded_and_exact(config,tmp_path):
    import random
    cfg=map_config(config,tmp_path)
    ext=MapExtension(cfg)
    try:
        g=grid();g.info.width=g.info.height=257
        rng=random.Random(42);g.data=[rng.randrange(-1,101) for _ in range(257*257)]
        ext.offer_grid(g);wait_until(lambda:ext.map_seen);ready(ext)
        packets=[];now=0
        while True:
            msg=ext.poll('session-1',now);now+=1
            assert msg is not None and len(json.dumps(msg).encode())<65536
            packets.append(msg);ack(ext,msg)
            if msg['type']=='map.snapshot.available':break
        chunks=[base64.b64decode(m['payload']['data_base64']) for m in packets if m['type']=='map.snapshot.chunk']
        assert len(chunks)>1 and max(map(len,chunks))<=8192
        assert zlib.decompress(b''.join(chunks))==bytes(v&255 for v in g.data)
    finally:ext.close()


def test_stage_work_and_reply_queues_are_bounded(config,tmp_path,monkeypatch):
    import threading
    from map_helpers import catalog,stage_message
    from robot_gateway.map_models import occupancy
    cfg=map_config(config,tmp_path,catalog_sync_enabled=True)
    ext=MapExtension(cfg);entered=threading.Event();release=threading.Event()
    original=ext.store.stage
    def delayed(*args):
        entered.set();assert release.wait(3)
        return original(*args)
    monkeypatch.setattr(ext.store,'stage',delayed)
    try:
        ready(ext)
        msg=stage_message(cfg,occupancy(grid(),cfg),catalog(),'a'*64,now=time.time())
        ext.receive(msg);assert entered.wait(2)
        for i in range(4):
            other=dict(msg,message_id='queued-'+str(i));ext.receive(other)
        with pytest.raises(ProtocolError,match='QUEUE_FULL'):ext.receive(dict(msg,message_id='overflow'))
        assert len(ext.stages)==4
        release.set();wait_until(lambda:len(ext.replies)==4)
        assert len(ext.replies)<=4
    finally:release.set();ext.close()


def test_all_extension_examples_validate():
    from pathlib import Path
    import robot_gateway.map_protocol as protocol
    examples=json.loads((Path(protocol.__file__).parent/'protocol/map-zone-v1.examples.json').read_text())
    assert {m['type'] for m in examples['messages']}==set(SCHEMA['properties']['type']['enum'])
    for message in examples['messages']:validate(message)


def test_revisited_content_has_new_transfer_identity(config,tmp_path):
    cfg=map_config(config,tmp_path);ext=MapExtension(cfg)
    try:
        ext.offer_grid(grid());wait_until(lambda:ext.map_seen);ready(ext)
        first=ext.poll('session-1',0)
        old_hash=ext.snapshot.metadata['snapshot_hash']
        ext.next_grid=0;ext.offer_grid(grid(data=[0,0,0,0]))
        wait_until(lambda:ext.snapshot.metadata['snapshot_hash']!=old_hash)
        ext.next_grid=0;g=grid();g.header.stamp.sec+=1;ext.offer_grid(g)
        wait_until(lambda:ext.snapshot.metadata['snapshot_hash']==old_hash)
        # Even without polling B or reconnecting, A2 cannot reuse A1's pending packet.
        assert ext.pending is None
        second=ext.poll('session-1',2)
        assert first['payload']['snapshot_hash']==second['payload']['snapshot_hash']
        assert first['payload']['transfer_id']!=second['payload']['transfer_id']
        assert first['message_id']!=second['message_id']
    finally:ext.close()
