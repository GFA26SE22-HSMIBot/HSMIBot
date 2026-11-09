"""Real HTTP clients against a loopback contract fixture, not a deployed Backend."""

import hashlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import socket
import threading
import uuid

import pytest

from robot_agent.adapters.media_upload import MediaUploader
from robot_agent.media.capture_api_client import CaptureApiClient, CaptureApiError
from robot_agent.media.local_media_store import LocalMediaStore
from robot_agent.media.media_journal import MediaJournal
from robot_agent.media.runtime import CaptureRuntime


JPEG = b'\xff\xd8loopback-camera-fixture\xff\xd9'


@pytest.fixture
def backend():
    state = {'requestId': str(uuid.uuid4()), 'houseId': 4, 'robotId': 9, 'origin': 'USER',
             'mode': 'SNAPSHOT', 'captureStatus': 'QUEUED', 'claimToken': None,
             'media': {'id': 81, 'uploadStatus': 'PENDING'}}
    evidence = {'drop': None, 'uploads': [], 'charged': 0, 'key_count': 0}

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):  # noqa: N802
            assert self.path == '/api/gateway/robots/9/captures/pending'
            self._authenticate()
            self._respond([state] if state['media']['uploadStatus'] != 'AVAILABLE' else [])

        def _authenticate(self):
            assert self.headers['X-Robot-Gateway-Key'] == 'test-key'
            evidence['key_count'] += 1

        def do_POST(self):  # noqa: N802
            self._authenticate()
            raw = self.rfile.read(int(self.headers.get('Content-Length', '0')))
            if self.path.endswith('/claim'):
                assert state['requestId'] in self.path
                state['claimToken'] = state['claimToken'] or str(uuid.uuid4())
                state['captureStatus'] = 'CAPTURING'
                stage = 'claim'
            elif self.path.endswith('/result'):
                result = json.loads(raw)
                assert result['claimToken'] == state['claimToken']
                assert result['status'] == 'LOCAL_READY'
                state['captureStatus'] = 'LOCAL_READY'
                state['localManifest'] = {key: result[key] for key in ('mimeType', 'sizeBytes', 'sha256')}
                stage = 'result'
            else:
                assert self.path == '/api/gateway/robots/9/media/81/upload'
                assert state['captureStatus'] == 'LOCAL_READY'
                body = raw.split(b'\r\n\r\n', 1)[1].rsplit(b'\r\n--', 1)[0]
                assert body == JPEG
                manifest = {'mimeType': 'image/jpeg', 'fileSize': len(body),
                            'sha256': hashlib.sha256(body).hexdigest()}
                assert manifest['sha256'] == state['localManifest']['sha256']
                evidence['uploads'].append(body)
                if state['media']['uploadStatus'] != 'AVAILABLE':
                    evidence['charged'] += len(body)
                state['media'].update(manifest, uploadStatus='AVAILABLE')
                stage = 'upload'
            if evidence['drop'] == stage:
                evidence['drop'] = None
                self.connection.shutdown(socket.SHUT_RDWR)
                self.connection.close()
                return
            self._respond(state['media'] if stage == 'upload' else state)

        def _respond(self, value):
            data = json.dumps({'data': value}).encode()
            self.send_response(200)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def log_message(self, *args):
            pass

    server = ThreadingHTTPServer(('127.0.0.1', 0), Handler)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    yield f'http://127.0.0.1:{server.server_address[1]}', state, evidence
    server.shutdown()
    server.server_close()
    thread.join(timeout=5)


@pytest.mark.parametrize('drop', [None, 'claim', 'result', 'upload'])
def test_http_response_loss_and_robot_restart_preserve_media_identity(backend, tmp_path, drop):
    url, remote, evidence = backend
    evidence['drop'] = drop
    api = CaptureApiClient(url, 9, 'test-key')
    uploader = MediaUploader(url, 9, 'test-key', attempts=1)
    store = LocalMediaStore(tmp_path)
    clock = [1000]
    journal = MediaJournal(tmp_path, clock=lambda: clock[0])
    captures, ai_reads = [], []

    class Camera:
        def fresh_jpeg(self, **kwargs):
            captures.append(True)
            return {'jpeg': JPEG}

    def ai(identity, path):
        ai_reads.append((identity, path.read_bytes()))
        return {'status': 'COMPLETED'}

    try:
        runtime = CaptureRuntime(api, journal, store, Camera(), uploader, ai)
        runtime.tick()
        journal.close()
        journal = MediaJournal(tmp_path, clock=lambda: clock[0])
        runtime = CaptureRuntime(api, journal, store, Camera(), uploader, ai)
        clock[0] += 400
        runtime.tick()
        runtime.tick()
        job = journal.get(remote['requestId'])
        assert (job['capture_state'], job['ai_state'], job['upload_state']) == ('LOCAL_READY', 'COMPLETED', 'AVAILABLE')
        assert len(captures) == len(ai_reads) == 1
        assert evidence['charged'] == len(JPEG)
        assert len(evidence['uploads']) == (2 if drop == 'upload' else 1)
        assert store.path(remote['requestId']).read_bytes() == JPEG
    finally:
        journal.close()


@pytest.mark.parametrize('origin', ['http://public.example', 'https://example.test/path',
                                     'https://user:secret@example.test', 'file:///tmp/media'])
def test_capture_client_enforces_existing_transport_and_credential_boundary(origin):
    with pytest.raises(ValueError):
        CaptureApiClient(origin, 9, 'test-key')


def test_client_rejects_cross_robot_and_invalid_identifiers(backend):
    url, state, _ = backend
    api = CaptureApiClient(url, 9, 'test-key')
    for field, wrong in [('robotId', 10), ('requestId', '../escape'), ('houseId', None)]:
        altered = dict(state, **{field: wrong})
        with pytest.raises(CaptureApiError, match='RESPONSE_INVALID'):
            api.validate_job(altered)
