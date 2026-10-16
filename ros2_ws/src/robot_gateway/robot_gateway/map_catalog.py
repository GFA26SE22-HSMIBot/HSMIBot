"""Read-only World Model compatibility and proposal validation, never activation."""

import hashlib
import json
import os
from pathlib import Path
import stat

from jsonschema import Draft202012Validator

from robot_gateway.map_models import MapError
from robot_gateway.map_protocol import SCHEMA
from robot_gateway.media_paths import open_directory
from robot_gateway.realtime_protocol import canonical, loads, _tree


def key(value):
    return str(value).strip()


def orientation(a, b, c):
    return (b['x']-a['x'])*(c['y']-a['y'])-(b['y']-a['y'])*(c['x']-a['x'])


def polygon(points):
    n = len(points)
    if len({(p['x'],p['y']) for p in points}) != n:
        raise MapError('DUPLICATE_VERTEX')
    area = sum(points[i]['x']*points[(i+1)%n]['y']-points[(i+1)%n]['x']*points[i]['y'] for i in range(n))
    if abs(area) < 1e-9:
        raise MapError('DEGENERATE_POLYGON')
    def intersect(a,b,c,d):
        o = [orientation(a,b,c), orientation(a,b,d), orientation(c,d,a), orientation(c,d,b)]
        if o[0]*o[1] < 0 and o[2]*o[3] < 0:
            return True
        for v,p,l,r in ((o[0],c,a,b),(o[1],d,a,b),(o[2],a,c,d),(o[3],b,c,d)):
            if abs(v) < 1e-9 and min(l['x'],r['x']) <= p['x'] <= max(l['x'],r['x']) and min(l['y'],r['y']) <= p['y'] <= max(l['y'],r['y']):
                return True
        return False
    for i in range(n):
        for j in range(i+1,n):
            if j == i+1 or i == 0 and j == n-1:
                continue
            if intersect(points[i],points[(i+1)%n],points[j],points[(j+1)%n]):
                raise MapError('SELF_INTERSECTING_POLYGON')


def validate_catalog(data, config):
    _tree(data)
    v = Draft202012Validator({'$ref':'#/$defs/catalog','$defs':SCHEMA['$defs']})
    if next(v.iter_errors(data), None) is not None:
        raise MapError('INVALID_CATALOG_SCHEMA')
    if key(data['map']['map_id']) != config.map_id or data['map']['frame_id'] != config.map_frame:
        raise MapError('CATALOG_MAP_FRAME_MISMATCH')
    indexes = {}
    for collection, idfield in (('zones','zone_id'),('endpoints','endpoint_id'),('endpoint_groups','endpoint_group_id')):
        index = set()
        for item in data[collection]:
            ident = key(item[idfield])
            if not ident or ident in index or key(item['map_id']) != config.map_id:
                raise MapError('CATALOG_ID_CONFLICT')
            index.add(ident)
            if collection == 'zones':
                polygon(item['boundary_data'])
        indexes[collection] = index
    for group in data['endpoint_groups']:
        ids, sequences = set(), set()
        for member in group['members']:
            ident, seq = key(member['endpoint_id']), member['sequence_no']
            if ident not in indexes['endpoints'] or ident in ids or seq in sequences:
                raise MapError('GROUP_REFERENCE_CONFLICT')
            ids.add(ident); sequences.add(seq)
    return hashlib.sha256(canonical(data).encode()).hexdigest()


def read_catalog(config):
    if not config.map_catalog_file:
        raise MapError('CATALOG_NOT_CONFIGURED')
    path = Path(config.map_catalog_file)
    directory = open_directory(str(path.parent))
    try:
        fd = os.open(path.name, os.O_RDONLY|os.O_NOFOLLOW|os.O_NONBLOCK, dir_fd=directory)
        with os.fdopen(fd,'r',encoding='utf-8') as stream:
            info = os.fstat(stream.fileno())
            if not stat.S_ISREG(info.st_mode) or info.st_size > 32768:
                raise MapError('CATALOG_FILE_LIMIT')
            raw = stream.read(32769)
        data = loads(raw,32768)
        return data, validate_catalog(data, config)
    finally:
        os.close(directory)
