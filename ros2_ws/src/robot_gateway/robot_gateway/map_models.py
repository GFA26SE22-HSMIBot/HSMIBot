"""Bounded, ROS-independent map/pose/path conversion. No navigation control."""

from collections import deque
from dataclasses import dataclass
import hashlib
import math
import zlib

from robot_gateway.realtime_protocol import canonical, utc_timestamp


class MapError(ValueError):
    pass


def number(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or abs(value) > 1e12:
        raise MapError('INVALID_NUMBER')
    return float(value)


def stamp(value):
    if type(value.sec) is not int or type(value.nanosec) is not int or value.sec < 0 or not 0 <= value.nanosec < 10**9:
        raise MapError('INVALID_STAMP')
    return value.sec + value.nanosec / 1e9


def quaternion(q):
    values = [number(getattr(q, k)) for k in ('x', 'y', 'z', 'w')]
    length = math.sqrt(sum(v*v for v in values))
    if abs(length - 1) > 0.01:
        raise MapError('INVALID_QUATERNION')
    return dict(zip(('x', 'y', 'z', 'w'), (v/length for v in values)))


def yaw(q):
    q = quaternion(q)
    return math.atan2(2*(q['w']*q['z']+q['x']*q['y']), 1-2*(q['y']**2+q['z']**2))


def planar(q):
    result = quaternion(q)
    if abs(result['x']) > 1e-6 or abs(result['y']) > 1e-6:
        raise MapError('NONPLANAR_ORIENTATION')
    return result


def grid_to_world(metadata, column, row):
    """Cell CENTER, row zero at grid origin. Rotation is never discarded."""
    o, r = metadata['origin'], metadata['resolution']
    q = o['orientation']
    angle = math.atan2(2*q['w']*q['z'], 1-2*q['z']**2)
    x, y = (column+0.5)*r, (row+0.5)*r
    return (o['position']['x']+math.cos(angle)*x-math.sin(angle)*y,
            o['position']['y']+math.sin(angle)*x+math.cos(angle)*y)


@dataclass(frozen=True)
class Snapshot:
    metadata: dict
    compressed: bytes


def occupancy(message, config):
    info = message.info
    w, h = info.width, info.height
    if type(w) is not int or type(h) is not int or not 0 < w*h <= config.map_max_cells or w <= 0 or h <= 0:
        raise MapError('MAP_CELL_LIMIT')
    if message.header.frame_id != config.map_frame:
        raise MapError('MAP_FRAME_MISMATCH')
    resolution = number(info.resolution)
    if resolution <= 0 or len(message.data) != w*h:
        raise MapError('INVALID_GRID')
    values = bytearray(w*h)
    for i, value in enumerate(message.data):
        if isinstance(value,bool) or not isinstance(value, int) or not -1 <= value <= 100:
            raise MapError('INVALID_OCCUPANCY')
        values[i] = value & 255
    geometry = dict(map_id=config.map_id, frame_id=message.header.frame_id, width=w,
        height=h, resolution=resolution, origin=dict(
            position={k:number(getattr(info.origin.position, k)) for k in ('x','y','z')},
            orientation=planar(info.origin.orientation)))
    digest = hashlib.sha256(canonical(geometry).encode()+b'\0'+values).hexdigest()
    compressed = zlib.compress(values, level=3)
    metadata = dict(geometry, schema_version=1, snapshot_hash=digest,
        observed_at=utc_timestamp(),
        data_sha256=hashlib.sha256(values).hexdigest(), compressed_sha256=hashlib.sha256(compressed).hexdigest(),
        source_stamp=stamp(message.header.stamp), load_stamp=stamp(info.map_load_time),
        clock_domain='ROS', identity_binding='CONFIGURED_UNVERIFIED',
        encoding='zlib-int8-row-major', cell_count=w*h, compressed_bytes=len(compressed),
        chunk_count=(len(compressed)+8191)//8192)
    metadata['transfer_id'] = hashlib.sha256(canonical(metadata).encode()).hexdigest()
    return Snapshot(metadata, compressed)


def pose(transform, config, ros_now):
    if transform.header.frame_id != config.map_frame or transform.child_frame_id != config.map_base_frame:
        raise MapError('TF_FRAME_MISMATCH')
    timestamp = stamp(transform.header.stamp)
    age = number(ros_now)-timestamp
    if timestamp == 0 or not -0.1 <= age <= config.map_tf_max_age:
        raise MapError('TF_STALE_OR_FUTURE')
    q = transform.transform.rotation
    planar(q)
    return dict(x=number(transform.transform.translation.x), y=number(transform.transform.translation.y),
                yaw=yaw(q), source_stamp=timestamp)


def path(message, config):
    if message.header.frame_id != config.map_frame:
        raise MapError('PATH_FRAME_MISMATCH')
    n = len(message.poses)
    if n > config.map_max_path_input:
        raise MapError('PATH_INPUT_LIMIT')
    points = []
    # Validate every input, then sample uniformly including both endpoints.
    selected = {round(i*(n-1)/(min(n,config.map_max_path_points)-1))
                for i in range(min(n,config.map_max_path_points))} if n > 1 else {0}
    for i, item in enumerate(message.poses):
        if item.header.frame_id not in ('', config.map_frame):
            raise MapError('PATH_FRAME_MISMATCH')
        point = dict(x=number(item.pose.position.x), y=number(item.pose.position.y),
                     yaw=yaw(item.pose.orientation), source_stamp=stamp(item.header.stamp))
        if i in selected:
            points.append(point)
    return dict(source_stamp=stamp(message.header.stamp), points=points,
                original_points=n, sampled=len(points) != n)


class Trail:
    def __init__(self, config):
        self.config = config
        self.points = deque(maxlen=config.map_trail_points)
        self.version = None

    def reset(self, version):
        if version != self.version:
            self.points.clear()
            self.version = version

    def sample(self, point):
        if self.points and point['source_stamp'] < self.points[-1]['source_stamp']:
            self.points.clear()  # Clock reset; never connect unrelated time epochs.
        self.expire(point['source_stamp'])
        if self.points:
            prev = self.points[-1]
            if point['source_stamp']-prev['source_stamp'] < self.config.map_pose_interval:
                return
            if math.hypot(point['x']-prev['x'], point['y']-prev['y']) < self.config.map_trail_distance:
                return
        self.points.append(dict(point))

    def expire(self, ros_now):
        while self.points and (ros_now-self.points[0]['source_stamp'] > self.config.map_trail_seconds
                               or ros_now < self.points[0]['source_stamp']):
            self.points.popleft()
