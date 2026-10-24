#!/usr/bin/env python3
"""Opt-in live TLS + anonymous-denial probe; NEVER sends PUBLISH/SUBSCRIBE or real credentials."""

import argparse
import socket
import ssl

from preflight import env_file, network_settings


def receive_exact(connection, size):
    result = b''
    while len(result) < size:
        part = connection.recv(size - len(result))
        if not part:
            raise ValueError('CONNECTION_CLOSED')
        result += part
    return result


def anonymous_probe(env):
    _address, name = network_settings(env)
    context = ssl.create_default_context(cafile=env['C6_BROKER_CA_FILE'])
    context.minimum_version = ssl.TLSVersion.TLSv1_2
    context.check_hostname = True
    context.verify_mode = ssl.CERT_REQUIRED
    with socket.create_connection((name, 8883), timeout=5) as raw:
        with context.wrap_socket(raw, server_hostname=name) as connection:
            connection.settimeout(5)
            client_id = b'c6-anonymous-denial-probe'
            # MQTT 5, clean start, no username/password/Will, no session expiry.
            body = b'\x00\x04MQTT\x05\x02\x00\x05\x00' + len(client_id).to_bytes(2,'big') + client_id
            connection.sendall(b'\x10' + bytes([len(body)]) + body)
            if receive_exact(connection, 1) != b'\x20':
                raise ValueError('CONNACK_REQUIRED')
            remaining, factor = 0, 1
            for index in range(4):
                value = receive_exact(connection, 1)[0]
                remaining += (value & 127) * factor
                if value < 128:
                    break
                factor *= 128
            else:
                raise ValueError('CONNACK_LENGTH_REJECTED')
            if not 3 <= remaining <= 4096:
                raise ValueError('CONNACK_LENGTH_REJECTED')
            reply = receive_exact(connection, remaining)
            if reply[0] != 0 or reply[1] not in (0x86, 0x87):
                raise ValueError('ANONYMOUS_NOT_EXPLICITLY_DENIED')
    return 'TLS_HOSTNAME_VERIFIED_ANONYMOUS_DENIED; credentials/ACL/E2E not certified'


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--env-file', required=True)
    parser.add_argument('--connect-approved', action='store_true', help='Explicit permission to connect to the running Broker')
    args = parser.parse_args(argv)
    if not args.connect_approved:
        print('C6_READINESS_NOT_RUN: --connect-approved required; no network contact')
        return 2
    try:
        print(anonymous_probe(env_file(args.env_file)))
        return 0
    except Exception:
        print('C6_READINESS_FAILED: TLS verification or anonymous denial failed; no credentials published')
        return 2


if __name__ == '__main__':
    raise SystemExit(main())
