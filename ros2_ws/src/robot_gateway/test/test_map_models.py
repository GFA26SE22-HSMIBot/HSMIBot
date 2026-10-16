from dataclasses import replace
import math
import zlib

import pytest

from map_helpers import grid,map_config,planned,q,transform
from robot_gateway.map_models import MapError,Trail,grid_to_world,occupancy,path,pose,yaw


def test_grid_semantics_and_origin_rotation(config,tmp_path):
    cfg=map_config(config,tmp_path)
    value=occupancy(grid(math.pi/2),cfg)
    assert zlib.decompress(value.compressed)==bytes([255,0,50,100])
    assert grid_to_world(value.metadata,0,0)==pytest.approx((9.75,20.25))
    assert grid_to_world(value.metadata,1,1)==pytest.approx((9.25,20.75))
    assert value.metadata['frame_id']=='map'
    assert value.metadata['source_stamp']==100
    assert value.metadata['origin']['orientation']['z']==pytest.approx(math.sin(math.pi/4))


def test_hash_excludes_timestamps_includes_geometry_and_cells(config,tmp_path):
    cfg=map_config(config,tmp_path);g=grid()
    a=occupancy(g,cfg)
    g.header.stamp.sec+=1
    assert occupancy(g,cfg).metadata['snapshot_hash']==a.metadata['snapshot_hash']
    g.info.resolution+=0.1
    assert occupancy(g,cfg).metadata['snapshot_hash']!=a.metadata['snapshot_hash']
    g.info.resolution-=0.1;g.data[0]=0
    assert occupancy(g,cfg).metadata['snapshot_hash']!=a.metadata['snapshot_hash']


@pytest.mark.parametrize('change', ['size','negative','cells','frame','resolution','nonplanar','quaternion','stamp'])
def test_invalid_map(config,tmp_path,change):
    cfg=map_config(config,tmp_path);g=grid()
    if change=='size':g.info.width=0
    if change=='negative':g.data[0]=-2
    if change=='cells':cfg=replace(cfg,map_max_cells=3)
    if change=='frame':g.header.frame_id='odom'
    if change=='resolution':g.info.resolution=float('nan')
    if change=='nonplanar':g.info.origin.orientation=q();g.info.origin.orientation.x=0.001
    if change=='quaternion':g.info.origin.orientation.w=0
    if change=='stamp':g.header.stamp.nanosec=10**9
    with pytest.raises(MapError):occupancy(g,cfg)


@pytest.mark.parametrize('angle', [0,math.pi/2,-math.pi/2,math.pi,-2.8])
def test_quaternion_yaw(config,tmp_path,angle):
    cfg=map_config(config,tmp_path)
    assert yaw(q(angle))==pytest.approx(angle)
    assert pose(transform(angle=angle),cfg,100.5)['yaw']==pytest.approx(angle)


@pytest.mark.parametrize('change', ['old','zero','future','parent','child','invalid'])
def test_invalid_pose(config,tmp_path,change):
    cfg=map_config(config,tmp_path);tf=transform()
    if change=='old':tf.header.stamp.sec=90
    if change=='zero':tf.header.stamp.sec=0
    if change=='future':tf.header.stamp.sec=102
    if change=='parent':tf.header.frame_id='odom'
    if change=='child':tf.child_frame_id='base_link'
    if change=='invalid':tf.transform.rotation.w=0
    with pytest.raises(MapError):pose(tf,cfg,100)


def test_path_sampling_and_empty(config,tmp_path):
    cfg=map_config(config,tmp_path,map_max_path_points=4)
    p=path(planned(20),cfg)
    assert len(p['points'])==4 and p['sampled']
    assert p['points'][0]['x']==0 and p['points'][-1]['x']==19
    assert path(planned(0),cfg)['points']==[]


@pytest.mark.parametrize('change', ['parent','child','count','nan'])
def test_path_rejection(config,tmp_path,change):
    cfg=map_config(config,tmp_path);p=planned()
    if change=='parent':p.header.frame_id='odom'
    if change=='child':p.poses[1].header.frame_id='odom'
    if change=='count':p=planned(cfg.map_max_path_input+1)
    if change=='nan':p.poses[1].pose.position.x=float('nan')
    with pytest.raises(MapError):path(p,cfg)


def test_trail_limits_retention_version_and_clock_reset(config,tmp_path):
    cfg=map_config(config,tmp_path,map_trail_points=3,map_trail_seconds=2.0)
    trail=Trail(cfg);trail.reset('a')
    for t in range(5):trail.sample(dict(x=float(t),y=0.,yaw=0.,source_stamp=float(t)))
    assert len(trail.points)==3
    trail.sample(dict(x=4.,y=0.,yaw=0.,source_stamp=4.6))
    assert len(trail.points)==2  # old sample expires; stationary is downsampled
    trail.reset('b');assert not trail.points
    trail.sample(dict(x=0.,y=0.,yaw=0.,source_stamp=10.))
    trail.sample(dict(x=1.,y=0.,yaw=0.,source_stamp=1.))
    assert len(trail.points)==1
