"""FULL's existing local AI container: no builds, model downloads or camera work."""

import json
import os
from pathlib import Path
import re
import stat
import urllib.request


CONFIG = Path('/etc/hsmibot-full/face-ai.json')
DEFAULT_CONTAINER = 'hsmibot-face-ai-face-ai-1'


def private_json(path):
    path = Path(path)
    if not path.is_absolute() or any(p.is_symlink() for p in (path, *path.parents)):
        raise ValueError('FACE_AI_UNSAFE_CONFIG_PATH')
    info = path.stat()
    if not stat.S_ISREG(info.st_mode) or info.st_mode & 0o077:
        raise ValueError('FACE_AI_CONFIG_MUST_BE_PRIVATE')
    with os.fdopen(os.open(path, os.O_RDONLY | getattr(os, 'O_NOFOLLOW', 0)), 'r') as stream:
        raw = stream.read(16385)
    if len(raw) > 16384:
        raise ValueError('FACE_AI_CONFIG_TOO_LARGE')
    return json.loads(raw)


def validate(config):
    if (not isinstance(config, dict) or set(config) != {'container', 'token_file', 'model_root', 'storage_fs_uuid'}
            or not all(isinstance(v, str) and v for v in config.values())
            or not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_.-]{0,127}', config['container'])
            or not re.fullmatch(r'[A-Fa-f0-9-]{8,64}', config['storage_fs_uuid'])
            or not all(Path(config[k]).is_absolute() for k in ('token_file', 'model_root'))):
        raise ValueError('FACE_AI_CONFIG_INVALID')
    return dict(config)


def load(path=CONFIG):
    if not Path(path).exists() and not Path(path).is_symlink():
        return None
    return validate(private_json(path))


def token(config):
    value = private_json(config['token_file']).get('ai_token')
    if not isinstance(value, str) or not value.strip() or any(c in value for c in '\r\n'):
        raise ValueError('FACE_AI_TOKEN_INVALID')
    return value


def preflight(config, inventory, run):
    """Read-only host validation; never expose Docker environment or credentials."""
    item = inventory.get(config['container'])
    if not item or item['state'] not in ('running', 'exited', 'created'):
        raise ValueError('FACE_AI_CONTAINER_MISSING_OR_UNUSABLE')
    token(config)
    root = Path(config['model_root'])
    if any(p.is_symlink() for p in (root, *root.parents)):
        raise ValueError('FACE_AI_UNSAFE_MODEL_ROOT')
    for name in ('scrfd_10g_bnkps.onnx', 'glintr100.onnx'):
        path = root / 'antelopev2' / name
        if path.is_symlink() or path.parent.is_symlink() or not path.is_file():
            raise ValueError('FACE_AI_MODEL_FILES_MISSING')
    code, out, _ = run(('findmnt', '-n', '-o', 'UUID', '-T', str(root)), 10, None)
    if code or out.strip() != config['storage_fs_uuid']:
        raise ValueError('FACE_AI_SSD_NOT_MOUNTED')
    code, out, _ = run(('docker', 'inspect', '--format', '{{json .Mounts}}', item['id']), 10, None)
    if code:
        raise ValueError('FACE_AI_MOUNTS_UNVERIFIED')
    mounts = json.loads(out)
    matches = [m for m in mounts if m.get('Destination') == '/app/models']
    if (len(matches) != 1 or matches[0].get('RW') is not False
            or matches[0].get('Type') != 'bind' or matches[0].get('Source') != str(root)):
        raise ValueError('FACE_AI_MODEL_BIND_INVALID')


class NoRedirect(urllib.request.HTTPRedirectHandler):
    def redirect_request(self, *args, **kwargs):
        return None


def probe(config, opener=None):
    opener = opener or urllib.request.build_opener(urllib.request.ProxyHandler({}), NoRedirect()).open
    headers = {'Authorization': 'Bearer ' + token(config)}
    for path in ('/ready', '/internal/v1/models'):
        req = urllib.request.Request('http://127.0.0.1:8100' + path, headers=headers)
        with opener(req, timeout=3) as response:
            raw = response.read(16385)
        if len(raw) > 16384:
            raise ValueError('FACE_AI_RESPONSE_TOO_LARGE')
        data = json.loads(raw)
        if path == '/ready':
            if data.get('status') != 'READY':
                raise ValueError('FACE_AI_NOT_READY')
        else:
            models = data.get('models')
            if not isinstance(models, list) or len(models) != 1:
                raise ValueError('FACE_AI_MODEL_INVALID')
            model = models[0]
            if (model.get('loaded') is not True or model.get('detector') != 'scrfd_10g_kps'
                    or model.get('recognizer') != 'arcface_r100'
                    or model.get('detectorFile') != 'scrfd_10g_bnkps.onnx'
                    or model.get('recognizerFile') != 'glintr100.onnx'
                    or not isinstance(model.get('fingerprint'), str)
                    or not re.fullmatch('[0-9a-f]{64}', model['fingerprint'])):
                raise ValueError('FACE_AI_MODEL_INVALID')
    return 'READY SCRFD_10G + ArcFace_R100 fingerprint=' + model['fingerprint']
