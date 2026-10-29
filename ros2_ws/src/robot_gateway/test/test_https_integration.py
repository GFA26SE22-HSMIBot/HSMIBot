"""Real loopback HTTPS, synthetic files, and a proposed-contract mock."""

from dataclasses import replace
from email.parser import BytesParser
from email.policy import default
import hashlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import io
import json
import socket
import ssl
import subprocess
import threading
import time
from unittest.mock import Mock

import pytest

from robot_gateway.events import parse_result
from robot_gateway.media_paths import MediaFiles
from robot_gateway.upload_client import HttpsUploader, UploadError, read_token, retry_after_seconds
from robot_gateway.worker import Worker


@pytest.fixture(scope='module')
def certificate(tmp_path_factory):
    root = tmp_path_factory.mktemp('gateway-tls')
    cert, key = root / 'cert.pem', root / 'key.pem'
    subprocess.run([
        'openssl', 'req', '-x509', '-newkey', 'rsa:2048', '-nodes',
        '-keyout', str(key), '-out', str(cert), '-days', '1',
        '-subj', '/CN=localhost', '-addext', 'subjectAltName=DNS:localhost',
    ], check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    return cert, key


@pytest.fixture
def backend(config, tmp_path, certificate):
    assets, calls, actions = {}, [], []

    class Handler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'

        def log_message(self, *args):
            pass

        def do_POST(self):
            try:
                assert self.path == '/api/v1/robot/media'
                assert self.headers['Authorization'] == 'Bearer test-only-token'
                length = int(self.headers['Content-Length'])
                assert length < 1024 * 1024
                body = self.rfile.read(length)
                msg = BytesParser(policy=default).parsebytes(
                    ('Content-Type: ' + self.headers['Content-Type'] + '\r\n\r\n').encode() + body)
                parts = list(msg.iter_parts())
                meta = json.loads(parts[0].get_payload(decode=True))
                binary = parts[1].get_payload(decode=True)
                digest = hashlib.sha256(binary).hexdigest()
                assert digest == meta['sha256']
                assert len(binary) == meta['size_bytes']
                assert 'file_path' not in meta['capture']
                key = self.headers['Idempotency-Key']
                calls.append({'key': key, 'meta': meta})
                action = actions.pop(0) if actions else 201
                receipt = dict(backend_media_id='asset-' + str(len(assets)),
                               source_media_id=meta['media_id'], sha256=digest,
                               processing_status='STORED')
                if action in (200, 201, 'drop', 'close', 'chunked'):
                    if key in assets and assets[key]['sha256'] != digest:
                        action = 409
                    else:
                        receipt = assets.setdefault(key, receipt)
                if action == 'drop':
                    self.connection.shutdown(socket.SHUT_RDWR)
                    self.connection.close()
                    return
                if action == 'slow':
                    time.sleep(0.15)
                    action = 201
                if action == 'bad':
                    action, receipt = 201, {}
                payload = json.dumps(receipt).encode()
                if action == 'deep':
                    action, payload = 201, b'[' * 1500 + b']' * 1500
                if action == 'oversized':
                    action, payload = 201, b'x' * 17000
                self.send_response(201 if action in ('close', 'chunked') else action)
                if action == 'chunked':
                    self.send_header('Transfer-Encoding', 'chunked')
                else:
                    self.send_header('Content-Length', str(len(payload)))
                if action in ('close', 'chunked'):
                    self.send_header('Connection', 'close')
                    self.close_connection = True
                self.send_header('Content-Type', 'application/json')
                if action == 429:
                    self.send_header('Retry-After', '2')
                self.end_headers()
                if action == 'chunked':
                    self.wfile.write(f'{len(payload):x}\r\n'.encode() + payload + b'\r\n0\r\n\r\n')
                else:
                    self.wfile.write(payload)
            except (BrokenPipeError, ConnectionResetError):
                pass

    cert, key = certificate
    server = ThreadingHTTPServer(('127.0.0.1', 0), Handler)
    server.daemon_threads = True
    context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    context.load_cert_chain(str(cert), str(key))
    server.socket = context.wrap_socket(server.socket, server_side=True)
    thread = threading.Thread(target=server.serve_forever)
    thread.start()
    token = tmp_path / 'token'
    token.write_text('test-only-token')
    token.chmod(0o600)
    cfg = replace(config, upload_enabled=True,
                  upload_url=f'https://localhost:{server.server_port}/api/v1/robot/media',
                  token_file=str(token), ca_file=str(cert), io_timeout=1.0)
    yield cfg, assets, calls, actions
    server.shutdown()
    server.server_close()
    thread.join()


@pytest.mark.parametrize('mode', ['SNAPSHOT', 'VIDEO'])
def test_real_https_upload(backend, capture, store, mode):
    cfg, assets, calls, _ = backend
    event = parse_result(json.dumps(capture(mode)), cfg)
    store.ingest(event)
    worker = Worker(cfg, store, HttpsUploader(cfg))
    worker.tick()
    result = store.get(event['idempotency_key'])
    assert result['status'] == 'UPLOADED'
    assert len(assets) == 1
    assert calls[0]['meta']['mime_type'] == ('image/jpeg' if mode == 'SNAPSHOT' else 'video/mp4')


@pytest.mark.parametrize('status,retryable', [
    (400, False), (401, False), (403, False), (409, False), (413, False),
    (415, False), (422, False), (408, True), (429, True), (500, True), (503, True),
    (302, False),
])
def test_http_failures(backend, event, status, retryable):
    cfg, _, _, actions = backend
    actions.append(status)
    with MediaFiles(cfg).open(event) as (stream, checksum, _):
        with pytest.raises(UploadError) as caught:
            HttpsUploader(cfg).upload(event, stream, checksum)
    assert caught.value.retryable == retryable
    if status == 429:
        assert caught.value.retry_after == 2


def test_lost_response_retry_is_idempotent(backend, event, store):
    cfg, assets, calls, actions = backend
    actions.extend(['drop', 200])
    now = [100.0]
    store.clock = lambda: now[0]
    store.ingest(event)
    worker = Worker(cfg, store, HttpsUploader(cfg))
    worker.tick()
    assert store.get(event['idempotency_key'])['status'] == 'RETRY_WAIT'
    now[0] += 1000
    worker.tick()
    assert store.get(event['idempotency_key'])['status'] == 'UPLOADED'
    assert len(assets) == 1
    assert len(calls) == 2
    assert calls[0]['key'] == calls[1]['key']


@pytest.mark.parametrize('action', ['close', 'chunked'])
def test_success_with_connection_close(backend, event, store, action):
    cfg, _, _, actions = backend
    actions.append(action)
    store.ingest(event)
    Worker(cfg, store, HttpsUploader(cfg)).tick()
    assert store.get(event['idempotency_key'])['status'] == 'UPLOADED'


def test_final_response_read_closes_socket_before_next_timeout(config, event, tmp_path, monkeypatch):
    """HTTPResponse can close its last socket reference on the final read1."""
    token = tmp_path / 'token'
    token.write_text('test-only-token')
    token.chmod(0o600)
    cfg = replace(config, upload_enabled=True, upload_url='https://backend.invalid/media', token_file=str(token))
    data = b'synthetic-upload'
    checksum = hashlib.sha256(data).hexdigest()
    event['capture']['size_bytes'] = len(data)
    receipt = dict(backend_media_id='test-asset', source_media_id=event['media_id'],
                   sha256=checksum, processing_status='STORED')
    closed = False
    sock = Mock()

    def settimeout(_timeout):
        if closed:
            raise OSError('socket closed by completed HTTPResponse')

    def final_read(_size):
        nonlocal closed
        closed = True
        return json.dumps(receipt).encode()

    sock.settimeout.side_effect = settimeout
    response = Mock(status=201)
    response.read1.side_effect = final_read
    response.isclosed.side_effect = lambda: closed
    connection = Mock(sock=sock)
    connection.getresponse.return_value = response
    monkeypatch.setattr('robot_gateway.upload_client.http.client.HTTPSConnection', lambda *args, **kwargs: connection)
    assert HttpsUploader(cfg).upload(event, io.BytesIO(data), checksum) == receipt
    response.read1.assert_called_once()


@pytest.mark.parametrize('action,code', [
    ('deep', 'invalid_receipt'), ('oversized', 'response_too_large'),
])
def test_malformed_receipt_is_controlled_error(backend, event, action, code):
    cfg, _, _, actions = backend
    actions.append(action)
    with MediaFiles(cfg).open(event) as (stream, checksum, _):
        with pytest.raises(UploadError, match=code):
            HttpsUploader(cfg).upload(event, stream, checksum)


def test_tls_verification_required(backend, event):
    cfg, _, _, _ = backend
    cfg = replace(cfg, ca_file='')
    with MediaFiles(cfg).open(event) as (stream, checksum, _):
        with pytest.raises(UploadError, match='tls_verification_failed'):
            HttpsUploader(cfg).upload(event, stream, checksum)


@pytest.mark.parametrize('action', ['slow', 'slow_total', 'bad'])
def test_timeout_or_bad_receipt(backend, event, action):
    cfg, _, _, actions = backend
    actions.append('slow' if action == 'slow_total' else action)
    if action == 'slow':
        cfg = replace(cfg, io_timeout=0.03)
    if action == 'slow_total':
        cfg = replace(cfg, total_timeout=0.03)
    with MediaFiles(cfg).open(event) as (stream, checksum, _):
        with pytest.raises(UploadError) as caught:
            HttpsUploader(cfg).upload(event, stream, checksum)
    assert caught.value.retryable


def test_token_permissions_and_header_injection(tmp_path):
    token = tmp_path / 'token'
    token.write_text('abc')
    token.chmod(0o644)
    with pytest.raises(UploadError, match='unsafe_token_file'):
        read_token(token)
    token.chmod(0o600)
    token.write_text('abc\r\nInjected: header')
    with pytest.raises(UploadError, match='invalid_token_file'):
        read_token(token)


@pytest.mark.parametrize('value,expected', [('99999', 300), ('-1', 0), ('junk', 0), ('2', 2)])
def test_retry_after_bounds(value, expected):
    assert retry_after_seconds(value, 300) == expected
