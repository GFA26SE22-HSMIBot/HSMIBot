#!/usr/bin/env python3
"""Offline verification of previously fetched official registry metadata, never an image pull."""

import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parent


def verify(root=ROOT):
    lock = json.loads((root / 'image-lock.json').read_bytes())
    evidence = root / 'evidence'
    values = {}
    for name, key in (('registry-index.json', 'index_digest'),
                      ('registry-arm64-manifest.json', 'arm64_digest'),
                      ('registry-arm64-config.json', 'config_digest')):
        raw = (evidence / name).read_bytes()
        if 'sha256:' + hashlib.sha256(raw).hexdigest() != lock[key]:
            raise ValueError('IMAGE_EVIDENCE_DIGEST_MISMATCH')
        values[key] = json.loads(raw)
    manifests = values['index_digest']['manifests']
    arm = [value for value in manifests if value['platform'].get('architecture') == 'arm64'
           and value['platform'].get('os') == 'linux']
    if (len(arm) != 1 or arm[0]['digest'] != lock['arm64_digest'] or
            arm[0]['platform'].get('variant') != 'v8' or
            values['arm64_digest']['config']['digest'] != lock['config_digest']):
        raise ValueError('IMAGE_PLATFORM_CHAIN_MISMATCH')
    config = values['config_digest']
    if (config['architecture'] != 'arm64' or config['os'] != 'linux' or
            config['config']['Labels']['org.opencontainers.image.version'] != lock['version'] or
            'VERSION=' + lock['version'] not in config['config']['Env'] or
            lock['repository'] != 'docker.io/library/eclipse-mosquitto' or
            lock['image'] != 'eclipse-mosquitto:' + lock['tag'] + '@' + lock['arm64_digest']):
        raise ValueError('OFFICIAL_IMAGE_IDENTITY_MISMATCH')
    return lock


if __name__ == '__main__':
    try:
        print('REGISTRY_EVIDENCE_VALID; ' + verify()['image'] + '; no image or runtime tested')
    except Exception:
        raise SystemExit('IMAGE_PIN_REJECTED')
