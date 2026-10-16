"""Synthetic ROS message fixtures; no Agent, Nav2, SLAM or hardware imports."""
from dataclasses import replace
from copy import deepcopy
import math
from types import SimpleNamespace as NS

from realtime_helpers import rt_config
from robot_gateway.realtime_protocol import envelope, utc_timestamp


def map_config(config,tmp_path,**changes):
    return replace(rt_config(config,tmp_path),map_telemetry_enabled=True,
                   map_id='map_classroom_2',**changes)


def stamp(t=100):
    return NS(sec=int(t),nanosec=round((t-int(t))*1e9))


def q(angle=0):
    return NS(x=0.,y=0.,z=math.sin(angle/2),w=math.cos(angle/2))


def grid(angle=0,data=None):
    return NS(header=NS(frame_id='map',stamp=stamp()),info=NS(width=2,height=2,
        resolution=0.5,origin=NS(position=NS(x=10.,y=20.,z=0.),orientation=q(angle)),
        map_load_time=stamp(10)),data=[-1,0,50,100] if data is None else data)


def transform(t=100,x=1.,angle=0):
    return NS(header=NS(frame_id='map',stamp=stamp(t)),child_frame_id='base_footprint',
        transform=NS(translation=NS(x=x,y=2.,z=0.),rotation=q(angle)))


def planned(n=4,t=100):
    return NS(header=NS(frame_id='map',stamp=stamp(t)),poses=[NS(
        header=NS(frame_id='map',stamp=stamp(t)),pose=NS(position=NS(x=float(i),y=1.,z=0.),
        orientation=q())) for i in range(n)])


def catalog():
    return dict(schema_version=1,map=dict(map_id='map_classroom_2',map_name='Synthetic',
        map_version='local-fixture-v1',frame_id='map',status='ACTIVE'),zones=[dict(
        zone_id='zone',map_id='map_classroom_2',zone_name='Synthetic zone',zone_type='ROOM',
        boundary_data=[dict(x=0.,y=0.),dict(x=2.,y=0.),dict(x=2.,y=2.),dict(x=0.,y=2.)],
        restricted=False,allowed_robot=True,status='ACTIVE')],endpoints=[dict(
        endpoint_id='endpoint',map_id='map_classroom_2',endpoint_name='Synthetic endpoint',
        endpoint_type='NAVIGATION',position_x=1.,position_y=1.,orientation=0.,tolerance=0.2,status='ACTIVE')],
        endpoint_groups=[])


def extension_message(config,kind,payload,ident='map-request-1',correlation=None):
    return envelope(config,kind,payload,message_id=ident,session_id='session-1',
                    correlation_id=correlation)


def stage_message(config,snapshot,data,base_hash,version=1,ident='proposal-1',now=100):
    msg = extension_message(config,'world.catalog.stage',dict(schema_version=1,
        map_id=config.map_id,snapshot_hash=snapshot.metadata['snapshot_hash'],
        base_catalog_hash=base_hash,config_version=version,catalog=deepcopy(data)),ident=ident)
    msg.update(timestamp=utc_timestamp(now),expires_at=utc_timestamp(now+20))
    return msg
