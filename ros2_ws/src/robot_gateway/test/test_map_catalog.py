import copy
from dataclasses import replace
import json
from pathlib import Path

import pytest

from map_helpers import catalog,grid,map_config,stage_message
from robot_gateway.map_catalog import read_catalog,validate_catalog
from robot_gateway.map_models import MapError,occupancy
from robot_gateway.map_store import MapStore


def test_read_only_actual_world_model_compatible(config,tmp_path):
    source=Path(__file__).resolve().parents[2]/'robot_agent/config/world_model.json'
    cfg=map_config(config,tmp_path,map_catalog_file=str(source))
    before=source.read_bytes()
    data,digest=read_catalog(cfg)
    assert data['map']['map_version']=='local-fixture-v1'
    assert len(data['zones'])==2 and len(digest)==64
    assert source.read_bytes()==before


@pytest.mark.parametrize('change', ['frame','map','bowtie','line','duplicate','endpoint_nan','tolerance','group','duplicate_id','speed'])
def test_catalog_rejects_invalid_geometry_and_identity(config,tmp_path,change):
    cfg=map_config(config,tmp_path);data=catalog()
    if change=='frame':data['map']['frame_id']='odom'
    if change=='map':data['zones'][0]['map_id']='other'
    if change=='bowtie':data['zones'][0]['boundary_data']=[dict(x=0,y=0),dict(x=3,y=3),dict(x=0,y=3),dict(x=2,y=0)]
    if change=='line':data['zones'][0]['boundary_data']=[dict(x=i,y=0) for i in range(3)]
    if change=='duplicate':data['zones'][0]['boundary_data'][1]=data['zones'][0]['boundary_data'][0]
    if change=='endpoint_nan':data['endpoints'][0]['position_x']=float('nan')
    if change=='tolerance':data['endpoints'][0]['tolerance']=0
    if change=='group':data['endpoint_groups']=[dict(endpoint_group_id='g',map_id=cfg.map_id,group_name='g',group_type='PATROL',members=[dict(endpoint_id='missing',sequence_no=0)])]
    if change=='duplicate_id':data['endpoints'].append(copy.deepcopy(data['endpoints'][0]))
    if change=='speed':data['zones'][0]['speed_limit']=-1
    with pytest.raises((MapError,ValueError)):validate_catalog(data,cfg)


def test_snapshot_restart_and_staging_never_activates(config,tmp_path):
    cfg=map_config(config,tmp_path,catalog_sync_enabled=True)
    store=MapStore(cfg);snap=occupancy(grid(),cfg);data=catalog();digest=validate_catalog(data,cfg)
    try:
        store.save(snap)
        msg=stage_message(cfg,snap,data,digest)
        result=store.stage(msg,snap,data,digest,100)
        assert result['status']=='STAGED_NOT_ACTIVE' and result['activation']=='BLOCKED'
        assert store.stage(msg,snap,data,digest,1000)==result  # durable duplicate, even after expiry
        store.close();store=MapStore(cfg)
        assert store.load()==snap
        assert store.stage(msg,snap,data,digest,1000)==result
        changed=copy.deepcopy(msg);changed['payload']['catalog']['zones'][0]['restricted']=True
        with pytest.raises(MapError,match='MESSAGE_ID_CONFLICT'):store.stage(changed,snap,data,digest,100)
        same_version=copy.deepcopy(changed);same_version['message_id']='new-id'
        assert store.stage(same_version,snap,data,digest,100)['code']=='CATALOG_STALE_OR_CONFLICT'
        newer=stage_message(cfg,snap,data,digest,version=2,ident='new-version')
        assert store.stage(newer,snap,data,digest,100)['status']=='STAGED_NOT_ACTIVE'
        older=stage_message(cfg,snap,data,digest,version=1,ident='old-version')
        assert store.stage(older,snap,data,digest,100)['status']=='REJECTED'
        assert data==catalog()  # proposal never mutates active representation
    finally:store.close()


@pytest.mark.parametrize('change', ['disabled','expired','snapshot','base','semantic_version'])
def test_stage_conflicts(config,tmp_path,change):
    cfg=map_config(config,tmp_path,catalog_sync_enabled=change!='disabled')
    snap=occupancy(grid(),cfg);data=catalog();digest=validate_catalog(data,cfg)
    msg=stage_message(cfg,snap,data,digest)
    if change=='snapshot':msg['payload']['snapshot_hash']='f'*64
    if change=='base':msg['payload']['base_catalog_hash']='f'*64
    if change=='semantic_version':msg['payload']['catalog']['map']['map_version']='other'
    store=MapStore(cfg)
    try:assert store.stage(msg,snap,data,digest,200 if change=='expired' else 100)['status']=='REJECTED'
    finally:store.close()


def test_map_state_limits_identity_symlinks_and_rollback(config,tmp_path):
    cfg=map_config(config,tmp_path);store=MapStore(cfg)
    try:
        store.config=replace(cfg,min_free_bytes=10**30)
        with pytest.raises(MapError):store.save(occupancy(grid(),cfg))
        assert store.load() is None and not store.db.in_transaction
    finally:store.close()
    with pytest.raises(MapError,match='IDENTITY'):MapStore(replace(cfg,map_id='other'))
    state=Path(cfg.state_dir)/'maps.sqlite3';state.chmod(0o644)
    with pytest.raises(MapError,match='UNSAFE'):MapStore(cfg)


def test_catalog_symlink_rejected(config,tmp_path):
    target=tmp_path/'source.json';target.write_text(json.dumps(catalog()))
    link=tmp_path/'link.json';link.symlink_to(target)
    cfg=map_config(config,tmp_path,map_catalog_file=str(link))
    with pytest.raises(OSError):read_catalog(cfg)


def test_proposal_limit_preserves_existing_records(config,tmp_path):
    cfg=map_config(config,tmp_path,catalog_sync_enabled=True);store=MapStore(cfg)
    data=catalog();digest=validate_catalog(data,cfg);snap=occupancy(grid(),cfg)
    try:
        for i in range(128):
            store.stage(stage_message(cfg,snap,data,digest,version=i+1,ident=str(i)),snap,data,digest,100)
        with pytest.raises(MapError,match='PROPOSAL_LIMIT'):
            store.stage(stage_message(cfg,snap,data,digest,version=129),snap,data,digest,100)
        assert store.db.execute('SELECT count(*) FROM proposals').fetchone()[0]==128
    finally:store.close()
