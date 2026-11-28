"""Manual configuration integration: real parser/store/SQLite/coordinator, fake HTTPS/ROS."""
import copy
import hashlib
import io
import json
from pathlib import Path
import queue
import sqlite3
import tempfile
import time
from types import SimpleNamespace
from unittest.mock import Mock, patch
import pytest

from helpers import ROOT
from robot_agent.configuration import AppliedConfiguration, ConfigurationError, LocalMap, decode
from robot_mqtt_gateway.config_sync import (RuntimeConfiguration, SyncCoordinator, Settings,
    BackendClient, UnconfiguredRuntime, notification, pending, NoRedirect)

FIXTURE = ROOT / 'docs/contracts/config-sync-v1'

@pytest.fixture
def local(tmp_path_factory):
    # The byte-identical cross-repo fixture was generated from a raster that is no longer the deployed
    # official map; pin a registry to that raster (still in the repo) so these tests exercise sync semantics.
    # The FULL pin is the hash-verified registered map, so no constant needs patching.
    meta = json.loads((FIXTURE/'snapshot.json').read_bytes())['configuration']['map']
    nav = tmp_path_factory.mktemp('navigation')
    (nav/'config').mkdir()
    (nav/'config/active-map.json').write_text(json.dumps(dict(schema_version='1.0', active_map=dict(
        map_name=meta['mapKey']+'.yaml', image_name=meta['mapKey']+'.pgm',
        yaml_sha256=meta['yamlSha256'], image_sha256=meta['imageSha256']))))
    return LocalMap(nav, ROOT/'ros2_ws/src/slam/maps')

def test_deployed_official_map_rejects_a_snapshot_for_another_map():
    raw=(FIXTURE/'snapshot.json').read_bytes();req=json.loads((FIXTURE/'request.json').read_bytes())
    deployed=LocalMap(ROOT/'ros2_ws/src/navigation', ROOT/'ros2_ws/src/slam/maps')
    assert deployed.record['map_name']!=json.loads(raw)['configuration']['map']['mapKey']+'.yaml'
    with pytest.raises(ConfigurationError,match='MAP_MISMATCH'):AppliedConfiguration(raw,pending(req,9),deployed)

def test_registered_map_pin_rejects_bad_names_and_hash_mismatch(tmp_path):
    record=json.loads((ROOT/'ros2_ws/src/navigation/config/active-map.json').read_text())['active_map']
    (tmp_path/'config').mkdir()
    def pin(**changes):
        (tmp_path/'config/active-map.json').write_text(json.dumps(dict(schema_version='1.0',active_map=dict(record,**changes))))
    pin()
    assert LocalMap(tmp_path, ROOT/'ros2_ws/src/slam/maps').record==record
    for change in (dict(map_name='../'+record['map_name']),dict(map_name='map.yml'),dict(map_name=7),
                   dict(yaml_sha256='0'*64),dict(image_sha256='0'*64)):
        pin(**change)
        with pytest.raises(ConfigurationError,match='MAP_MISMATCH'):LocalMap(tmp_path, ROOT/'ros2_ws/src/slam/maps')

def document(version=8, change=None):
    data = json.loads((FIXTURE/'snapshot.json').read_bytes())
    data['configVersion'] = version
    data['requestId'] = f'00000000-0000-4000-8000-{version:012d}'
    if change:
        change(data)
    data['configurationHash'] = hashlib.sha256(json.dumps(data['configuration'], sort_keys=True).encode()).hexdigest()
    raw = json.dumps(data, sort_keys=True, separators=(',', ':')).encode()
    req = dict(schemaVersion=1, robotId=9, requestId=data['requestId'], configVersion=version,
               snapshotSha256=hashlib.sha256(raw).hexdigest(), status='PENDING_SYNC')
    return raw, req

@pytest.fixture
def runtime(tmp_path, local):
    value = RuntimeConfiguration(tmp_path.resolve(), local)
    yield value
    value.close()

class Client:
    settings = SimpleNamespace(robot_id=9)
    def __init__(self, raw=None, request=None):
        self.raw, self.request, self.acks = raw, request, []
        self.recoveries = self.downloads = 0
        self.busy = self.fail_ack = self.interrupted = False
    def recover(self):
        self.recoveries += 1
        return self.request
    def claim(self, req):
        return dict(req, status='DEFERRED' if self.busy else 'SYNCING')
    def snapshot(self, req):
        self.downloads += 1
        if self.interrupted:
            raise ConfigurationError('DOWNLOAD_FAILED')
        return self.raw
    def acknowledge(self, body):
        if self.fail_ack:
            raise ConfigurationError('ACK_FAILED')
        self.acks.append(body)
        if body['status'] != 'DEFERRED':
            self.request = None

class Transport:
    ready = True
    epoch = 1
    def __init__(self): self.events = queue.Queue()
    def pop_config(self):
        try:return self.events.get_nowait()
        except queue.Empty:return None

def coordinator(runtime, client, idle=lambda:True):
    return SyncCoordinator(runtime, client, idle, Transport())

def test_canonical_cross_repo_fixture(local):
    raw=(FIXTURE/'snapshot.json').read_bytes();req=json.loads((FIXTURE/'request.json').read_bytes())
    prepared=AppliedConfiguration(raw,pending(req,9),local)
    ack=json.loads((FIXTURE/'ack.json').read_bytes())
    assert prepared.request['snapshotSha256']==ack['snapshotSha256']
    assert notification((FIXTURE/'notification.json').read_bytes(),9)==req
    assert len(prepared.world_model.endpoints)==len(prepared.world_model.zones)==1

@pytest.mark.parametrize('mutate,code',[
 (lambda d:d.update(schemaVersion=2),'SCHEMA_UNSUPPORTED'),
 (lambda d:d['configuration']['map'].update(imageSha256='0'*64),'MAP_MISMATCH'),
 (lambda d:d['configuration']['map'].update(width=1),'MAP_MISMATCH'),
 (lambda d:d['configuration']['endpoints'][0].update(x=9999),'WAYPOINT_INVALID'),
 (lambda d:d['configuration']['endpoints'][0].update(x=float('nan')),'CONFIG_INVALID'),
 (lambda d:d['configuration']['zones'][0].update(polygon=[{'x':0,'y':0}]*3),'ZONE_INVALID'),
 (lambda d:d['configuration']['endpoints'][0].update(mapId=True),'CONFIG_INVALID'),
 (lambda d:d.update(generatedAt='invalid'),'CONFIG_INVALID'),
 (lambda d:d.update(robotId=99),'CONFIG_INVALID'),
])
def test_invalid_snapshot_rejected(local,mutate,code):
    raw,req=document(change=mutate)
    with pytest.raises(ConfigurationError,match=code):AppliedConfiguration(raw,req,local)

def test_safe_endpoint_type_is_accepted_in_configuration_sync(local):
    """SAFE is an emergency-retreat candidate: accepted by config sync, not a patrol stop."""
    raw,req=document(change=lambda d:d['configuration']['endpoints'][0].update(type='SAFE',name='Safe retreat'))
    prepared=AppliedConfiguration(raw,req,local)
    ep=prepared.world_model.endpoints[0]
    assert ep.endpoint_type=='SAFE'
    assert ep.endpoint_name=='Safe retreat'

def test_backend_registration_doubles_match_the_9_decimal_yaml(local):
    # Live map 16: YAML 0.050000001 / -2.578746304, Backend 0.05000000074505806 / -2.5787463041540706.
    res, (x, y, yaw) = local.params['resolution'], local.params['origin']
    def shift(d, dr, dx):
        d['configuration']['map'].update(resolution=res + dr, origin=[x + dx, y - dx, yaw])
    raw, req = document(change=lambda d: shift(d, -2.5e-10, -1.5e-10))
    assert AppliedConfiguration(raw, req, local).request['configVersion'] == 8
    for dr, dx in ((2e-6, 0), (0, 2e-6)):
        raw, req = document(change=lambda d: shift(d, dr, dx))
        with pytest.raises(ConfigurationError, match='MAP_MISMATCH'):
            AppliedConfiguration(raw, req, local)

def test_backend_rendered_yaml_hash_is_accepted_but_the_pgm_still_pins_the_map(local):
    # Live map 16: robot YAML 66153ee5..., Mapping Studio registration YAML abf52576... (same PGM 1aa20eac...).
    rendered = hashlib.sha256(b'resolution: 0.05000000074505806\n').hexdigest()
    raw, req = document(change=lambda d: d['configuration']['map'].update(yamlSha256=rendered))
    assert AppliedConfiguration(raw, req, local).request['configVersion'] == 8
    for change in (dict(imageSha256=rendered), dict(yamlSha256='0'*63), dict(yamlSha256=None)):
        raw, req = document(change=lambda d: d['configuration']['map'].update(change))
        with pytest.raises(ConfigurationError, match='MAP_MISMATCH'):
            AppliedConfiguration(raw, req, local)

def test_config_sync_and_gateway_pose_share_one_map_tolerance():
    from robot_agent.configuration import MAP_TOLERANCE
    from robot_mqtt_gateway import full_ros
    assert MAP_TOLERANCE == full_ros.MAP_TOLERANCE

@pytest.mark.parametrize('stamp',['2026-11-13T06:34:13Z','2026-11-13T06:34:13.1Z','2026-11-13T06:34:13.123Z',
                                  '2026-11-13T06:34:13.123456789Z','2026-11-13T13:34:13.12345+07:00'])
def test_java_instant_precisions_are_accepted(local,stamp):
    raw,req=document(change=lambda d:d.update(generatedAt=stamp))
    assert AppliedConfiguration(raw,req,local).document['generatedAt']==stamp

@pytest.mark.parametrize('stamp',['2026-11-13T06:34:13.123','2026-11-13T06:34:13'])
def test_generated_at_needs_an_offset(local,stamp):
    raw,req=document(change=lambda d:d.update(generatedAt=stamp))
    with pytest.raises(ConfigurationError,match='CONFIG_INVALID'):AppliedConfiguration(raw,req,local)

def test_invalid_duplicate_json_and_notification():
    for raw in (b'{"a":1,"a":2}',b'{',b'{"a":NaN}'):
        with pytest.raises(ConfigurationError):decode(raw)
    with pytest.raises(ConfigurationError):notification(b'{}',9)
    with pytest.raises(ConfigurationError):notification((FIXTURE/'notification.json').read_bytes(),10)

def test_startup_without_manual_request_is_idle_no_periodic_version_poll(runtime):
    client=Client();sync=coordinator(runtime,client)
    sync.tick();sync.thread.join(2)
    for _ in range(10):sync.tick()
    assert client.recoveries==1 and client.downloads==0
    assert runtime.applied_version is None and not runtime.navigation_permitted({})
    sync.transport.epoch=2;sync.retry_at=0;sync.tick();sync.thread.join(2)
    assert client.recoveries==2 and client.downloads==0

def test_apply_actual_consumers_persist_and_restart(runtime,local,tmp_path):
    raw,req=document();client=Client(raw,req);sync=coordinator(runtime,client)
    before=(ROOT/'ros2_ws/src/navigation/config/start-pose.json.example').read_bytes()
    sync.work()
    assert runtime.applied_version==8 and client.acks[-1]['status']=='APPLIED'
    ep=runtime.world_model.endpoints[0]
    assert runtime.navigation_permitted(dict(x=ep.position_x,y=ep.position_y,yaw=ep.orientation,frame_id='map'))
    assert not runtime.navigation_permitted(dict(x=999,y=ep.position_y,yaw=0))
    restored=RuntimeConfiguration(tmp_path.resolve(),local)
    try:assert restored.applied_version==8 and restored.world_model.endpoints==runtime.world_model.endpoints
    finally:restored.close()
    assert before==(ROOT/'ros2_ws/src/navigation/config/start-pose.json.example').read_bytes()

def test_duplicate_request_and_ack_retry_no_reapply(runtime):
    raw,req=document();client=Client(raw,req);client.fail_ack=True;sync=coordinator(runtime,client);sync.work()
    assert runtime.applied_version==8 and runtime.activation_count==1 and len(runtime.outbox())==1
    client.fail_ack=False;sync.work();assert len(runtime.outbox())==0
    client.request=req;sync.work();assert runtime.activation_count==1 and client.downloads==1

def test_ack_outbox_survives_crash_restart(runtime,local,tmp_path):
    raw,req=document();client=Client(raw,req);client.fail_ack=True;coordinator(runtime,client).work()
    restarted=RuntimeConfiguration(tmp_path.resolve(),local)
    try:
        client.fail_ack=False;coordinator(restarted,client).work()
        assert client.acks[-1]['appliedVersion']==8 and not restarted.outbox()
        assert client.downloads==1
    finally:restarted.close()

@pytest.mark.parametrize('busy_backend,busy_local',[(True,False),(False,True)])
def test_defer_preserves_active_mission_without_download(runtime,busy_backend,busy_local):
    raw,req=document();client=Client(raw,req);client.busy=busy_backend
    sync=coordinator(runtime,client,lambda:not busy_local);sync.work()
    assert client.downloads==0 and runtime.applied_version is None and sync.wake
    client.busy=False;sync.idle=lambda:True;sync.work();assert runtime.applied_version==8

def test_apply_rechecks_idle_boundary(runtime,local):
    raw,req=document();prepared=AppliedConfiguration(raw,req,local)
    assert runtime.apply(prepared,lambda:False)['status']=='DEFERRED'
    assert runtime.applied_version is None and not runtime.outbox()

@pytest.mark.parametrize('failure',['download','map','storage'])
def test_failure_preserves_lkg_and_true_version(runtime,failure):
    raw,req=document();coordinator(runtime,Client(raw,req)).work()
    changed=lambda d:d['configuration']['map'].update(imageSha256='0'*64)
    raw,req=document(9,changed if failure=='map' else None);client=Client(raw,req)
    if failure=='download':client.interrupted=True
    if failure=='storage':
        with patch.object(runtime,'apply',side_effect=sqlite3.OperationalError('full')):coordinator(runtime,client).work()
    else:coordinator(runtime,client).work()
    assert runtime.applied_version==8 and runtime.world_model.endpoints
    assert client.acks[-1]['status']!='APPLIED' and client.acks[-1]['appliedVersion']==8

def test_deletion_removes_stale_endpoint_and_lkg_retained(runtime):
    raw,req=document();coordinator(runtime,Client(raw,req)).work()
    ep=runtime.world_model.endpoints[0]
    raw,req=document(9,lambda d:d['configuration'].update(endpoints=[],zones=[]));coordinator(runtime,Client(raw,req)).work()
    assert runtime.world_model.endpoints==() and runtime.world_model.zones==()
    # Sync Now no longer gates targets: the Backend resolves them; only the official map cell matters.
    assert runtime.navigation_permitted(dict(x=ep.position_x,y=ep.position_y,yaw=0))
    assert runtime.db.execute("SELECT count(*) FROM snapshots WHERE slot='previous'").fetchone()[0]==1

def test_transport_config_notification_isolated_from_motion_queue():
    from robot_mqtt_gateway.full_transport import FullMqttTransport
    transport=FullMqttTransport.__new__(FullMqttTransport)
    transport.config_topic='hsmibot/v2/robots/hsmibot/config-sync/requests';transport.config_events=queue.Queue(8)
    transport.connected=True;transport.events=queue.Queue();client=Mock()
    msg=SimpleNamespace(topic=transport.config_topic,qos=1,retain=False,payload=(FIXTURE/'notification.json').read_bytes(),mid=2)
    transport.on_message(client,None,msg)
    assert transport.pop_config()==msg.payload and transport.events.empty()
    msg.retain=True;transport.on_message(client,None,msg);assert transport.pop_config() is None

def test_https_auth_headers_limits_and_no_redirect():
    settings=Settings('https://backend.example.test',9,'fixture-key')
    response=Mock();response.status=200;response.read1.side_effect=io.BytesIO(b'{"data":null}').read1;response.__enter__=lambda s:s;response.__exit__=lambda *a:None
    opener=Mock(return_value=response);client=BackendClient(settings,opener)
    assert client.recover() is None
    request=opener.call_args.args[0]
    assert request.full_url.endswith('/configuration-sync/pending')
    assert request.get_header('X-robot-gateway-key')=='fixture-key'
    assert opener.call_args.kwargs['timeout']==5.0
    with pytest.raises(ConfigurationError):NoRedirect().redirect_request(None,None,None,None,None,None)
    with pytest.raises(ConfigurationError):Settings('http://backend.example.test',9,'fixture-key')
    with pytest.raises(ConfigurationError):Settings('https://fixture-key@backend.example.test',9,'fixture-key')
    response.read1.side_effect=io.BytesIO(b'x'*(2*1024*1024+1)).read1
    with pytest.raises(ConfigurationError):client.recover()

def test_repeated_manual_request_same_version_has_new_receipt_without_reapply(runtime,local):
    raw,req=document();coordinator(runtime,Client(raw,req)).work()
    data=json.loads(raw);data['requestId']='00000000-0000-4000-8000-000000000999'
    raw=json.dumps(data).encode();next_req=dict(req,requestId=data['requestId'],snapshotSha256=hashlib.sha256(raw).hexdigest())
    client=Client(raw,next_req);coordinator(runtime,client).work()
    assert runtime.activation_count==1 and client.acks[-1]['requestId']==data['requestId']
    assert client.acks[-1]['status']=='APPLIED'

def test_downgrade_or_same_version_different_data_preserves_lkg(runtime):
    raw,req=document();coordinator(runtime,Client(raw,req)).work()
    for version in (7,8):
        raw,req=document(version,lambda d:d['configuration']['endpoints'][0].update(name='Changed'))
        req=dict(req,requestId=f'00000000-0000-4000-8000-{version+700:012d}')
        data=json.loads(raw);data['requestId']=req['requestId'];raw=json.dumps(data).encode();req['snapshotSha256']=hashlib.sha256(raw).hexdigest()
        client=Client(raw,req);coordinator(runtime,client).work()
        assert client.acks[-1]['status']=='SYNC_FAILED' and runtime.applied_version==8

def test_duplicate_notifications_recover_only_one_explicit_request(runtime):
    raw,req=document();client=Client(raw,req);sync=coordinator(runtime,client)
    for _ in range(3):sync.transport.events.put((FIXTURE/'notification.json').read_bytes())
    sync.tick();sync.thread.join(2)
    assert runtime.activation_count==1 and client.downloads==1
    sync.retry_at=0;sync.transport.events.put((FIXTURE/'notification.json').read_bytes());sync.tick();sync.thread.join(2)
    assert runtime.activation_count==1 and client.downloads==1

def test_download_network_timeout_and_http_credential_rejection():
    import urllib.error
    for error,code in [(TimeoutError(),'DOWNLOAD_FAILED'),
                       (urllib.error.HTTPError('https://fixture.test',401,'denied',{},None),'AUTH_FAILED')]:
        client=BackendClient(Settings('https://fixture.test',9,'fixture-key'),Mock(side_effect=error))
        with pytest.raises(ConfigurationError,match=code):client.recover()

def test_real_verified_https_manual_cycle(runtime,tmp_path):
    import datetime
    import ipaddress
    import ssl
    import threading
    from http.server import ThreadingHTTPServer, BaseHTTPRequestHandler
    from cryptography import x509
    from cryptography.x509.oid import NameOID
    from cryptography.hazmat.primitives import hashes, serialization
    from cryptography.hazmat.primitives.asymmetric import rsa
    key=rsa.generate_private_key(public_exponent=65537,key_size=2048)
    name=x509.Name([x509.NameAttribute(NameOID.COMMON_NAME,'Offline loopback')])
    now=datetime.datetime.now(datetime.timezone.utc)
    cert=(x509.CertificateBuilder().subject_name(name).issuer_name(name).public_key(key.public_key())
          .serial_number(x509.random_serial_number()).not_valid_before(now-datetime.timedelta(minutes=1))
          .not_valid_after(now+datetime.timedelta(hours=1))
          .add_extension(x509.SubjectAlternativeName([x509.IPAddress(ipaddress.ip_address('127.0.0.1'))]),critical=False)
          .sign(key,hashes.SHA256()))
    ca=tmp_path/'ca.pem';ca.write_bytes(cert.public_bytes(serialization.Encoding.PEM))
    private=tmp_path/'key.pem';private.write_bytes(key.private_bytes(serialization.Encoding.PEM,serialization.PrivateFormat.PKCS8,serialization.NoEncryption()));private.chmod(0o600)
    raw,req=document();acks=[];paths=[]
    class Handler(BaseHTTPRequestHandler):
        def log_message(self,*args):pass
        def process(self):
            paths.append(self.path)
            if self.headers.get('X-Robot-Gateway-Key')!='fixture-key':
                self.send_error(401);return
            if self.path.endswith('/pending'):body=json.dumps({'data':req}).encode()
            elif self.path.endswith('/claim'):body=json.dumps({'data':dict(req,status='SYNCING')}).encode()
            elif self.path.endswith('/snapshot'):body=raw
            elif self.path.endswith('/ack'):
                ack=json.loads(self.rfile.read(int(self.headers['Content-Length'])));acks.append(ack)
                body=json.dumps({'data':{k:ack[k] for k in ('requestId','status','appliedVersion')}}).encode()
            else:self.send_error(404);return
            self.send_response(200);self.send_header('Content-Type','application/json');self.send_header('Content-Length',str(len(body)));self.end_headers();self.wfile.write(body)
        do_GET=process
        do_POST=process
    server=ThreadingHTTPServer(('127.0.0.1',0),Handler)
    context=ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER);context.load_cert_chain(ca,private)
    server.socket=context.wrap_socket(server.socket,server_side=True)
    thread=threading.Thread(target=server.serve_forever,daemon=True);thread.start()
    try:
        base=f'https://127.0.0.1:{server.server_port}'
        client=BackendClient(Settings(base,9,'fixture-key',str(ca)));coordinator(runtime,client).work()
        assert runtime.applied_version==8 and acks[-1]['status']=='APPLIED' and len(paths)==4
        with pytest.raises(ConfigurationError,match='AUTH_FAILED'):BackendClient(Settings(base,9,'wrong',str(ca))).recover()
        with pytest.raises(ConfigurationError,match='DOWNLOAD_FAILED'):BackendClient(Settings(base,9,'fixture-key')).recover()
    finally:
        server.shutdown();server.server_close();thread.join(2)

def test_sqlite_transaction_failure_rolls_back_snapshot_and_lkg(runtime):
    raw,req=document();coordinator(runtime,Client(raw,req)).work()
    previous=runtime.db.execute("SELECT raw FROM snapshots WHERE slot='active'").fetchone()[0]
    runtime.db.execute("CREATE TRIGGER fail_apply BEFORE INSERT ON snapshots WHEN NEW.slot='active' BEGIN SELECT RAISE(ABORT,'fixture disk failure'); END")
    raw,req=document(9);client=Client(raw,req);coordinator(runtime,client).work()
    assert runtime.applied_version==8
    assert runtime.db.execute("SELECT raw FROM snapshots WHERE slot='active'").fetchone()[0]==previous
    assert runtime.db.execute("SELECT count(*) FROM snapshots WHERE slot='previous'").fetchone()[0]==0
    assert client.acks[-1]['status']=='SYNC_FAILED' and client.acks[-1]['appliedVersion']==8

def test_restart_recovers_only_previously_claimed_manual_request(runtime):
    raw,req=document();req['status']='SYNCING'
    client=Client(raw,req);sync=coordinator(runtime,client);sync.tick();sync.thread.join(2)
    assert runtime.applied_version==8 and client.downloads==1

def test_applied_world_model_reaches_actual_full_navigation_consumer(runtime):
    from test_full_ros_and_transport import FullRosTests
    facade=FullRosTests();facade.setUp();facade.ros.configuration=runtime
    raw,req=document();coordinator(runtime,Client(raw,req)).work()
    facade.adapter.move_to_point.assert_not_called()  # Sync itself never dispatches motion.
    ep=runtime.world_model.endpoints[0]
    params=dict(x=ep.position_x,y=ep.position_y,yaw=ep.orientation,frame_id='map',timeout_seconds=30,max_speed=.1)
    try:
        facade.ros.dispatch(dict(workflow_id='authorized-fixture',step_id='s',type='NAVIGATE',params=params))
        facade.ros.execution.thread.join(2)
        facade.adapter.move_to_point.assert_called_once_with(**params)
    finally:facade.ros.close()

def test_navigation_targets_need_only_a_free_official_map_cell(runtime,local):
    # Synthetic coordinates computed from the pinned raster: pixel 254 (FREE) and pixel 0 (OCCUPIED).
    free,occupied=dict(x=1.7275,y=0.6618,yaw=0.0,frame_id='map'),dict(x=1.25,y=-0.80,yaw=0.0,frame_id='map')
    assert runtime.applied_version is None and runtime.navigation_permitted(free)  # no Sync Now required
    assert not runtime.navigation_permitted(occupied) and not runtime.navigation_permitted(dict(free,x=999))
    assert not runtime.navigation_permitted(dict(free,frame_id='odom')) and not runtime.navigation_permitted(dict(free,yaw=None))
    runtime.syncing=True
    assert not runtime.navigation_permitted(free)  # never while a Sync Now is being applied
    runtime.syncing=False
    unconfigured=UnconfiguredRuntime(local)
    assert unconfigured.navigation_permitted(free) and not unconfigured.navigation_permitted(occupied)
