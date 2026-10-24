#!/usr/bin/env python3
"""Read-only static/deployment checks. No Docker, process spawning or network access."""

import argparse
import base64
from datetime import datetime, timezone, timedelta
import hashlib
import ipaddress
import json
import os
from pathlib import Path
import re
import stat

import yaml

from verify_image_pin import ROOT, verify

USERS = {'hsmibot-backend-active', 'hsmibot-robot'}
KEYS = {'C6_BROKER_' + suffix for suffix in (
    'ENABLED', 'BIND_IP', 'LAN_APPROVED', 'TLS_NAME', 'DATA_DIR',
    'PASSWORD_FILE', 'CA_FILE', 'CERT_FILE', 'KEY_FILE')}
CONF = {
    'allow_anonymous': ['false'], 'password_file': ['/run/broker/passwords'],
    'acl_file': ['/etc/mosquitto/acl'], 'persistence': ['true'],
    'persistence_location': ['/mosquitto/data/'], 'persistence_file': ['mosquitto.db'],
    'autosave_interval': ['5'], 'autosave_on_changes': ['false'],
    'persistent_client_expiration': ['1d'], 'message_size_limit': ['4096'],
    'max_packet_size': ['16384'], 'max_inflight_messages': ['8'],
    'max_inflight_bytes': ['32768'], 'max_queued_messages': ['128'],
    'max_queued_bytes': ['524288'], 'queue_qos0_messages': ['false'],
    'memory_limit': ['67108864'], 'retain_available': ['false'], 'sys_interval': ['0'],
    'log_dest': ['stdout'], 'log_type': ['error', 'warning', 'notice', 'information'],
    'connection_messages': ['true'], 'log_timestamp': ['true'],
    'listener': ['8883 0.0.0.0'], 'socket_domain': ['ipv4'], 'protocol': ['mqtt'],
    'accept_protocol_versions': ['5'], 'max_qos': ['1'], 'max_connections': ['8'],
    'use_username_as_clientid': ['true'], 'certfile': ['/run/broker/tls/server-chain.pem'],
    'keyfile': ['/run/broker/tls/server.key'], 'cafile': ['/run/broker/tls/ca.pem'],
    'tls_version': ['tlsv1.2'], 'require_certificate': ['false'],
}


def require(condition, code):
    if not condition:
        raise ValueError(code)


def directives(text):
    result = {}
    for line in text.splitlines():
        if not line.strip() or line.lstrip().startswith('#'):
            continue
        key, value = line.strip().split(None, 1)
        result.setdefault(key, []).append(value)
    return result


def acl_grants(text):
    grants, user = {}, None
    for line in text.splitlines():
        if not line.strip() or line.lstrip().startswith('#'):
            continue
        words = line.split()
        if len(words) == 2 and words[0] == 'user':
            user = words[1]
            require(user in USERS and user not in grants, 'ACL_PRINCIPAL_REJECTED')
            grants[user] = set()
        else:
            require(len(words) == 3 and words[0] == 'topic' and user is not None, 'ACL_DIRECTIVE_REJECTED')
            grant = tuple(words[1:])
            require(grant not in grants[user], 'ACL_DUPLICATE_GRANT')
            grants[user].add(grant)
    return grants


def expected_acl():
    root = 'hsmibot/v1/robots/hsmibot/'
    backend = {('write', root + 'commands'), ('write', root + 'result-acks'),
               ('read', root + 'command-acks'), ('read', root + 'step-results')}
    return {'hsmibot-backend-active': backend,
            'hsmibot-robot': {('read' if direction == 'write' else 'write', topic)
                             for direction, topic in backend}}


def static_check(root=ROOT):
    lock = verify(root)
    require(directives((root / 'mosquitto.conf').read_text()) == CONF, 'BROKER_CONFIG_REJECTED')
    require(acl_grants((root / 'acl').read_text()) == expected_acl(), 'BROKER_ACL_REJECTED')
    hash_targets = []
    for line in (root / 'deployment.sha256').read_text().splitlines():
        digest, target = line.split('  ')
        hash_targets.append(target)
        require(target in ('/etc/mosquitto/mosquitto.conf', '/etc/mosquitto/acl'), 'CONFIG_HASH_PATH_REJECTED')
        require(hashlib.sha256((root / Path(target).name).read_bytes()).hexdigest() == digest, 'CONFIG_HASH_MISMATCH')
    require(set(hash_targets) == {'/etc/mosquitto/mosquitto.conf', '/etc/mosquitto/acl'} and len(hash_targets) == 2, 'CONFIG_HASH_FIELDS_REQUIRED')
    compose = yaml.safe_load((root / 'compose.yaml').read_text())
    require(set(compose['services']) == {'broker'}, 'EXTRA_SERVICES_REJECTED')
    service = compose['services']['broker']
    for key in ('privileged', 'devices', 'network_mode', 'build', 'depends_on', 'pid', 'ipc', 'volumes_from', 'extends', 'command'):
        require(key not in service, 'UNSAFE_COMPOSE_OPTION')
    for key, value in dict(image=lock['image'], platform='linux/arm64', pull_policy='never',
        user='1883:1883', restart='no', read_only=True, cap_drop=['ALL'],
        security_opt=['no-new-privileges:true'], profiles=['broker-staging'],
        pids_limit=32, mem_limit='256m', mem_reservation='64m', cpus=0.5).items():
        require(service[key] == value, 'COMPOSE_CONTRACT_MISMATCH')
    require(len(service['ports']) == 1 and service['ports'][0] == dict(target=8883,
        published='8883', host_ip='${C6_BROKER_BIND_IP:?Set a reviewed Tailscale or approved LAN IPv4 address}',
        protocol='tcp'), 'PUBLICATION_BINDING_REJECTED')
    require(service['entrypoint'] == ['/bin/sh', '/etc/mosquitto/c6-entrypoint.sh'], 'ENTRYPOINT_REJECTED')
    require(service['healthcheck'] == dict(test=['CMD', '/bin/sh', '/etc/mosquitto/c6-healthcheck.sh'], interval='30s', timeout='3s', retries=3, start_period='10s'), 'HEALTHCHECK_REJECTED')
    require(compose['networks'] == {'wait-staging': {'external': True, 'name': 'hsmibot-wait-staging'}}, 'NETWORK_REJECTED')
    require(service['networks'] == {'wait-staging': dict(ipv4_address='172.30.78.4', aliases=['${C6_BROKER_TLS_NAME:?Set the actual certificate SAN DNS name}'])}, 'BROKER_NETWORK_ALIAS_REJECTED')
    targets = {volume['target']: volume for volume in service['volumes']}
    required = {'/etc/mosquitto/' + name for name in (
        'mosquitto.conf', 'acl', 'deployment.sha256', 'c6-entrypoint.sh', 'c6-healthcheck.sh')}
    required |= {'/mosquitto/data', '/run/broker/passwords', '/run/broker/tls/ca.pem',
                 '/run/broker/tls/server-chain.pem', '/run/broker/tls/server.key'}
    require(set(targets) == required and len(targets) == len(service['volumes']), 'MOUNTS_REJECTED')
    sources = {'/etc/mosquitto/' + name: './' + source for name, source in (
        ('mosquitto.conf','mosquitto.conf'), ('acl','acl'), ('deployment.sha256','deployment.sha256'),
        ('c6-entrypoint.sh','entrypoint.sh'), ('c6-healthcheck.sh','healthcheck.sh'))}
    for target, suffix, explanation in (
        ('/mosquitto/data','DATA_DIR','external persistent data directory'),
        ('/run/broker/passwords','PASSWORD_FILE','external hashed password file'),
        ('/run/broker/tls/ca.pem','CA_FILE','external public CA bundle'),
        ('/run/broker/tls/server-chain.pem','CERT_FILE','external server full chain'),
        ('/run/broker/tls/server.key','KEY_FILE','external private server key')):
        sources[target] = '${C6_BROKER_' + suffix + ':?Set the ' + explanation + '}'
    for target, volume in targets.items():
        require(volume['source'] == sources[target], 'UNREVIEWED_MOUNT_SOURCE')
        require(volume['type'] == 'bind' and volume['bind']['create_host_path'] is False, 'AUTO_CREATE_MOUNT_REJECTED')
        require(volume.get('read_only', False) == (target != '/mosquitto/data'), 'WRITABLE_MOUNT_REJECTED')
    require(all(key.startswith('C6_BROKER_') or key == 'TZ' for key in service['environment']), 'ENVIRONMENT_REJECTED')
    return lock


def env_file(path):
    require(Path(path).stat().st_size <= 16384, 'ENV_FILE_LIMIT')
    result = {}
    for line in Path(path).read_text().splitlines():
        if not line.strip() or line.lstrip().startswith('#'):
            continue
        key, value = line.split('=', 1)
        require(key in KEYS and key not in result, 'ENV_KEY_REJECTED')
        require(not any(char in value for char in ('$','`','\x00')), 'ENV_VALUE_REJECTED')
        result[key] = value
    require(set(result) == KEYS, 'ENV_FIELDS_REQUIRED')
    return result


def network_settings(env):
    require(env['C6_BROKER_ENABLED'] in ('true', 'false') and env['C6_BROKER_LAN_APPROVED'] in ('true', 'false'), 'ENV_BOOLEAN_REQUIRED')
    address = ipaddress.IPv4Address(env['C6_BROKER_BIND_IP'])
    tailscale = address in ipaddress.ip_network('100.64.0.0/10')
    lan = any(address in ipaddress.ip_network(cidr) for cidr in ('10.0.0.0/8','172.16.0.0/12','192.168.0.0/16'))
    require(tailscale or (lan and env['C6_BROKER_LAN_APPROVED'] == 'true'), 'BIND_ADDRESS_NOT_APPROVED')
    require(address not in ipaddress.ip_network('172.30.78.0/24'), 'DOCKER_BRIDGE_IS_NOT_HOST_BIND')
    name = env['C6_BROKER_TLS_NAME']
    require(isinstance(name, str) and '.' in name and len(name) <= 253 and
        all(re.fullmatch(r'[A-Za-z0-9](?:[A-Za-z0-9-]{0,61}[A-Za-z0-9])?', label) for label in name.split('.')) and
        not name.endswith(('.example','.invalid','.localhost')) and name != 'localhost', 'ACTUAL_TLS_DNS_NAME_REQUIRED')
    try:
        ipaddress.ip_address(name)
    except ValueError:
        return str(address), name
    raise ValueError('DNS_NAME_REQUIRED_NOT_IP_LITERAL')


def file_bytes(path, private=False, owner=1883, limit=1048576):
    path = Path(path)
    info = path.lstat()
    require(stat.S_ISREG(info.st_mode) and path.resolve() == path, 'REGULAR_NONSYMLINK_FILE_REQUIRED')
    require(info.st_size <= limit and not info.st_mode & 0o022, 'UNSAFE_ARTIFACT_SIZE_OR_MODE')
    if private:
        require(info.st_uid == owner and stat.S_IMODE(info.st_mode) == 0o600, 'PRIVATE_OWNER_MODE_REQUIRED')
    fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK | os.O_NOFOLLOW)
    try:
        after = os.fstat(fd)
        require((info.st_dev,info.st_ino,info.st_mode,info.st_uid) == (after.st_dev,after.st_ino,after.st_mode,after.st_uid) and stat.S_ISREG(after.st_mode), 'ARTIFACT_CHANGED')
        raw = b''
        while len(raw) <= limit:
            part = os.read(fd, min(65536, limit + 1 - len(raw)))
            if not part:
                break
            raw += part
        require(len(raw) <= limit, 'ARTIFACT_SIZE_LIMIT')
        return raw
    finally:
        os.close(fd)


def password_users(raw):
    values = {}
    for line in raw.decode('ascii').splitlines():
        user, encoded = line.split(':')
        require(user in USERS and user not in values, 'PASSWORD_PRINCIPALS_REJECTED')
        match = re.fullmatch(r'\$argon2id\$v=19\$m=([1-9][0-9]*),t=([1-9][0-9]*),p=([1-9][0-9]*)\$([A-Za-z0-9+/]+)\$([A-Za-z0-9+/]+)', encoded)
        require(match is not None, 'ARGON2ID_HASH_REQUIRED')
        require(len(base64.b64decode(match[4] + '=' * (-len(match[4]) % 4), validate=True)) >= 16 and
                len(base64.b64decode(match[5] + '=' * (-len(match[5]) % 4), validate=True)) >= 32, 'PASSWORD_HASH_TRUNCATED')
        require(encoded not in values.values(), 'DUPLICATE_PASSWORD_HASH')
        values[user] = encoded
    require(set(values) == USERS, 'EXACT_PASSWORD_PRINCIPALS_REQUIRED')
    return set(values)


def certificates(ca_raw, chain_raw, key_raw, name, now=None):
    from cryptography import x509
    from cryptography.hazmat.primitives import serialization, hashes
    from cryptography.x509.verification import PolicyBuilder, Store
    now = now or datetime.now(timezone.utc)
    anchors = x509.load_pem_x509_certificates(ca_raw)
    chain = x509.load_pem_x509_certificates(chain_raw)
    require(bool(anchors) and bool(chain), 'CERTIFICATES_REQUIRED')
    key = serialization.load_pem_private_key(key_raw, password=None)
    pub = lambda value: value.public_bytes(serialization.Encoding.DER, serialization.PublicFormat.SubjectPublicKeyInfo)
    require(pub(key.public_key()) == pub(chain[0].public_key()), 'SERVER_KEY_MISMATCH')
    verifier = PolicyBuilder().store(Store(anchors)).time(now).build_server_verifier(x509.DNSName(name))
    verifier.verify(chain[0], chain[1:])
    require(chain[0].not_valid_after_utc > now + timedelta(days=1), 'CERTIFICATE_EXPIRES_WITHIN_ONE_DAY')
    return [cert.fingerprint(hashes.SHA256()).hex() for cert in anchors]


def deployment_check(env, root=ROOT):
    require(os.name == 'posix' and hasattr(os, 'O_NOFOLLOW'), 'RUN_DEPLOYMENT_CHECK_ON_PI_POSIX')
    network_settings(env)
    repo = root.resolve().parents[2]
    for key in ('DATA_DIR','PASSWORD_FILE','CA_FILE','CERT_FILE','KEY_FILE'):
        path = Path(env['C6_BROKER_' + key])
        require(path.is_absolute() and '..' not in path.parts and not path.resolve().is_relative_to(repo), 'EXTERNAL_ABSOLUTE_PATH_REQUIRED')
    directory = Path(env['C6_BROKER_DATA_DIR'])
    info = directory.lstat()
    require(stat.S_ISDIR(info.st_mode) and info.st_uid == 1883 and stat.S_IMODE(info.st_mode) == 0o700 and
            directory.resolve() == directory, 'PERSISTENCE_DIRECTORY_OWNER_MODE_REQUIRED')
    password_users(file_bytes(env['C6_BROKER_PASSWORD_FILE'], private=True, limit=4096))
    fingerprints = certificates(file_bytes(env['C6_BROKER_CA_FILE']), file_bytes(env['C6_BROKER_CERT_FILE']),
        file_bytes(env['C6_BROKER_KEY_FILE'], private=True, limit=65536), env['C6_BROKER_TLS_NAME'])
    return fingerprints


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--env-file', help='Read-only Pi deployment artifact checks in addition to repository static checks')
    args = parser.parse_args(argv)
    try:
        static_check()
        report = dict(static='PASS', broker_started=False, network_tested=False, live_ready=False)
        if args.env_file:
            env = env_file(args.env_file)
            report['ca_sha256'] = deployment_check(env)
            report['deployment_artifacts'] = 'PASS'
            report['runtime_enabled'] = env['C6_BROKER_ENABLED'] == 'true'
        print(json.dumps(report, sort_keys=True))
        return 0
    except Exception:
        print('C6_PREFLIGHT_BLOCKED: configuration, identity, permissions or TLS artifacts rejected; no runtime started')
        return 2


if __name__ == '__main__':
    raise SystemExit(main())
