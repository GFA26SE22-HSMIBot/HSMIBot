"""One optional M5 worker; latest telemetry and an independent snapshot channel."""

import base64
from collections import deque
import hashlib
import json
import threading
import time

from robot_gateway.map_catalog import read_catalog
from robot_gateway.map_models import MapError, Trail, occupancy, path, pose
from robot_gateway.map_protocol import INBOUND, TYPES, validate
from robot_gateway.map_store import MapStore
from robot_gateway.realtime_protocol import envelope, loads, ProtocolError


class MapExtension:
    types = TYPES
    validate = staticmethod(validate)

    def __init__(self, config, log=lambda **_: None):
        self.config, self.log = config, log
        self.lock = threading.RLock()
        self.condition = threading.Condition(self.lock)
        self.store = MapStore(config)
        try:
            self.snapshot = self.store.load()
        except BaseException:
            self.store.close()
            raise
        self.catalog = self.catalog_hash = None
        self.trail = Trail(config)
        self.latest, self.sent = {}, {}
        self.stages, self.replies = deque(maxlen=4), deque(maxlen=4)
        self.grid = self.path_input = None
        self.generation = self.processed_generation = 0
        self.map_seen = False
        self.pose_was_live = False
        self.path_value = None
        self.next_grid = 0
        self.stop = False
        self.ready = False
        self.transfer_hash = None
        self.transfer_index = -1
        self.pending = None
        self.next_bulk = 0
        self.acked = deque(maxlen=16)
        self.error = None
        self.rejected = 0
        self.thread = threading.Thread(target=self.run,name='gateway-map-worker',daemon=False)
        self.thread.start()

    def reject(self, code):
        self.error = code
        self.rejected += 1
        self.log(event='map_extension_error',code=code)

    def offer_grid(self, message):
        if len(message.data) > self.config.map_max_cells:
            with self.lock:
                self.map_seen = False
            self.reject('MAP_CELL_LIMIT')
            return
        with self.condition:
            self.generation += 1
            self.grid = (self.generation,message)
            self.condition.notify()

    def offer_path(self, message):
        with self.condition:
            if len(message.poses) > self.config.map_max_path_input:
                self.path_value = None
                self.reject('PATH_INPUT_LIMIT')
                return
            self.path_input = (self.generation,message)
            self.condition.notify()

    def identity(self):
        return dict(schema_version=1,map_id=self.config.map_id,frame_id=self.config.map_frame,
                    snapshot_hash=self.snapshot.metadata['snapshot_hash'] if self.snapshot else None)

    def observe_transform(self, transform, ros_now, reason=None):
        """ROS executor: bounded arithmetic only, no disk/network/TF wait."""
        with self.lock:
            try:
                if not self.map_seen or self.generation != self.processed_generation:
                    raise MapError('MAP_IDENTITY_UNAVAILABLE')
                if reason:
                    raise MapError(reason)
                point = pose(transform,self.config,ros_now)
                status, code = 'LIVE', None
                if not self.pose_was_live:
                    self.trail.points.clear()  # Do not draw movement across a localization gap.
                self.trail.sample(point)
            except MapError as exc:
                point, status, code = None, 'UNAVAILABLE', str(exc)
            self.pose_was_live = point is not None
            self.trail.expire(ros_now)
            identity = self.identity()
            self.latest['robot.pose'] = dict(identity,clock_domain='ROS',status=status,reason=code,pose=point)
            self.latest['robot.localization.status'] = dict(identity,clock_domain='ROS',
                status='AVAILABLE' if point else 'UNAVAILABLE',reason=code,
                source_stamp=point['source_stamp'] if point else None,base_frame=self.config.map_base_frame)
            self.latest['robot.trail'] = dict(identity,clock_domain='ROS',
                status='LIVE' if point else 'STALE',points=list(self.trail.points))
            value = self.path_value
            path_status = 'UNAVAILABLE'
            if value is not None:
                age = ros_now-value['source_stamp']
                path_status = ('STALE' if not self.map_seen or self.generation != self.processed_generation
                               or value['source_stamp'] == 0 or not -0.1 <= age <= self.config.map_path_max_age
                               else 'LIVE' if value['points'] else 'EMPTY')
            self.latest['navigation.path'] = dict(identity,clock_domain='ROS',status=path_status,
                source_stamp=value['source_stamp'] if value else None,points=value['points'] if value else [],
                original_points=value['original_points'] if value else 0,sampled=value['sampled'] if value else False)

    def run(self):
        try:
            try:
                self.catalog,self.catalog_hash = read_catalog(self.config)
            except Exception:
                self.reject('CATALOG_UNAVAILABLE')
            while True:
                with self.condition:
                    if self.stop and not self.stages:
                        return
                    stage = self.stages.popleft() if self.stages else None
                    grid = self.grid if time.monotonic() >= self.next_grid and not self.stop else None
                    if grid:
                        self.grid = None
                        self.next_grid = time.monotonic()+self.config.map_snapshot_interval
                    incoming_path, self.path_input = self.path_input, None
                    if stage is None and grid is None and incoming_path is None:
                        self.condition.wait(timeout=0.05)
                        continue
                if stage is not None:
                    self.process_stage(stage)
                if grid is not None:
                    generation, message = grid
                    try:
                        snapshot = occupancy(message,self.config)
                        if self.snapshot is None or snapshot.metadata['snapshot_hash'] != self.snapshot.metadata['snapshot_hash']:
                            self.store.save(snapshot)
                        with self.lock:
                            if generation == self.generation:
                                changed = self.snapshot is None or self.snapshot.metadata['snapshot_hash'] != snapshot.metadata['snapshot_hash']
                                if changed:
                                    self.snapshot = snapshot
                                self.processed_generation = generation
                                self.map_seen = True
                                self.trail.reset(snapshot.metadata['snapshot_hash'])
                                if changed:
                                    self.path_value = None
                                    self.pose_was_live = False
                                    self.transfer_hash = None
                                    self.transfer_index = -1
                                    self.pending = None
                                    self.latest.clear(); self.sent.clear()
                    except Exception:
                        with self.lock:
                            self.map_seen = False
                        self.reject('MAP_REJECTED_OR_UNPERSISTED')
                if incoming_path is not None:
                    generation, message = incoming_path
                    try:
                        value = path(message,self.config)
                        with self.lock:
                            if self.map_seen and generation == self.processed_generation == self.generation:
                                self.path_value = value
                    except Exception:
                        with self.lock:
                            self.path_value = None
                        self.reject('PATH_REJECTED')
        except Exception:
            self.reject('MAP_WORKER_FAILED')

    def process_stage(self, message):
        try:
            with self.lock:
                snapshot = self.snapshot if self.map_seen and self.generation == self.processed_generation else None
            result = self.store.stage(message,snapshot,self.catalog,self.catalog_hash,time.time())
        except Exception as exc:
            result = dict(schema_version=1,status='REJECTED',code=str(exc) if isinstance(exc,MapError) else 'MAP_STORAGE_UNAVAILABLE',
                          config_version=None,activation='BLOCKED',catalog_hash=None)
        with self.lock:
            if len(self.replies) == self.replies.maxlen:
                self.reject('MAP_REPLY_QUEUE_FULL')
            self.replies.append((message['message_id'],result))

    def decode(self, raw, session):
        # Non-extension inputs retain the original M4 parser/error behavior.
        try:
            message = loads(raw,self.config.realtime_max_message_bytes)
        except ProtocolError:
            return None
        if not isinstance(message,dict) or message.get('type') not in TYPES:
            return None
        try:
            validate(message)
            if message['type'] not in INBOUND or message['robot_id'] != self.config.robot_id or message['session_id'] != session:
                raise ProtocolError('MAP_IDENTITY_DIRECTION_OR_SESSION')
            self.receive(message)
        except ProtocolError as exc:
            self.reject(exc.code)
        return True

    def receive(self, message):
        with self.condition:
            kind, body = message['type'],message['payload']
            if kind == 'map.integration.ready':
                self.ready = True
                self.transfer_hash = body['retained_snapshot_hash']
                self.transfer_index = (self.snapshot.metadata['chunk_count']+1
                    if self.snapshot and body['retained_snapshot_hash'] == self.snapshot.metadata['snapshot_hash'] else -1)
                self.pending = None
                self.sent.clear()
                self.acked.clear()
            elif not self.ready:
                raise ProtocolError('MAP_EXTENSION_NOT_NEGOTIATED')
            elif kind == 'map.integration.ack':
                ident = body['acked_message_id']
                if message['correlation_id'] != ident:
                    raise ProtocolError('INVALID_MAP_ACK')
                if self.pending and ident == self.pending['id']:
                    self.acked.append(ident)
                    self.transfer_index += 1
                    self.pending = None
                elif ident not in self.acked:
                    raise ProtocolError('INVALID_MAP_ACK')
            else:
                if len(self.stages) == self.stages.maxlen:
                    raise ProtocolError('MAP_STAGE_QUEUE_FULL')
                self.stages.append(message)
                self.condition.notify()

    def packet(self, kind, payload, session, ident=None, correlation=None, timestamp=None):
        result = envelope(self.config,kind,payload,session_id=session,
                          message_id=ident,correlation_id=correlation,timestamp=timestamp)
        validate(result)
        if len(json.dumps(result,ensure_ascii=False).encode()) > self.config.realtime_max_message_bytes:
            raise ProtocolError('MAP_WIRE_LIMIT')
        return result

    def poll(self, session, now):
        """Called only after M4 heartbeat and reliable event work; never performs I/O."""
        try:
            with self.lock:
                if not self.ready:
                    return None
                if self.replies:
                    ident,body = self.replies.popleft()
                    return self.packet('world.catalog.status',body,session,correlation=ident)
                snapshot = self.snapshot
                if snapshot and now >= self.next_bulk:
                    version = snapshot.metadata['snapshot_hash']
                    if self.transfer_hash != version:
                        self.transfer_hash,self.transfer_index,self.pending = version,-1,None
                    count = snapshot.metadata['chunk_count']
                    if self.pending:
                        if now >= self.pending['deadline']:
                            if self.pending['attempts'] >= 3:
                                self.transfer_index = count+1
                                self.pending = None
                                self.reject('MAP_TRANSFER_ACK_TIMEOUT')
                            else:
                                self.pending['attempts'] += 1
                                self.pending['deadline'] = now+self.config.realtime_ack_timeout
                                self.next_bulk = now+self.config.map_transport_interval
                                return self.packet(**self.pending['packet'],session=session)
                    elif self.transfer_index <= count:
                        index = self.transfer_index
                        if index == -1:
                            kind,body = 'map.metadata',snapshot.metadata
                        elif index < count:
                            kind = 'map.snapshot.chunk'
                            body = dict(schema_version=1,map_id=self.config.map_id,snapshot_hash=version,
                                transfer_id=snapshot.metadata['transfer_id'],index=index,
                                data_base64=base64.b64encode(snapshot.compressed[index*8192:(index+1)*8192]).decode('ascii'))
                        else:
                            kind = 'map.snapshot.available'
                            body = dict(schema_version=1,map_id=self.config.map_id,snapshot_hash=version,
                                transfer_id=snapshot.metadata['transfer_id'],
                                compressed_sha256=snapshot.metadata['compressed_sha256'],chunk_count=count,activation='NONE')
                        ident = 'map-'+hashlib.sha256((snapshot.metadata['transfer_id']+':'+str(index)).encode()).hexdigest()
                        packet = dict(kind=kind,payload=body,ident=ident,timestamp=snapshot.metadata['observed_at'])
                        result = self.packet(**packet,session=session)
                        self.pending = dict(id=ident,packet=packet,attempts=1,deadline=now+self.config.realtime_ack_timeout)
                        self.next_bulk = now+self.config.map_transport_interval
                        return result
                for kind,body in self.latest.items():
                    if self.sent.get(kind) != body:
                        self.sent[kind] = body
                        return self.packet(kind,body,session)
                if self.catalog and self.sent.get('world.catalog') != self.catalog_hash:
                    body = dict(self.identity(),catalog_hash=self.catalog_hash,catalog=self.catalog,
                                source='READ_ONLY_FILE',activation='UNCHANGED')
                    result = self.packet('world.catalog',body,session)
                    self.sent['world.catalog'] = self.catalog_hash
                    return result
                return None
        except (ProtocolError,ValueError):
            self.reject('MAP_OUTBOUND_REJECTED')
            return None

    def disconnect(self):
        with self.lock:
            self.ready = False
            self.pending = None
            self.sent.clear()

    def close(self):
        with self.condition:
            self.stop = True
            self.condition.notify()
        self.thread.join()
        self.store.close()
