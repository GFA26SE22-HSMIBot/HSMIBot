"""Independent JPEG lifecycle, durable restart windows and conservative retention."""

import copy
import errno
import os
import signal
import subprocess
import sys
from types import SimpleNamespace
import uuid

import pytest

from robot_agent.media.local_media_store import LocalMediaStore, StorageRootLock, validate_ssd
from robot_agent.media.media_journal import MediaJournal
from robot_agent.media.media_ai_worker import MediaAiWorker, TerminalAiError
from robot_agent.media.runtime import CaptureRuntime
from robot_agent.media.media_recovery import MediaRecovery


JPEG = b'\xff\xd8synthetic-camera-frame\xff\xd9'


class Clock:
    now = 1000

    def __call__(self):
        return self.now


class Camera:
    calls = 0

    def fresh_jpeg(self, **kwargs):
        self.calls += 1
        return {'jpeg': JPEG}


class Api:
    def __init__(self):
        self.job = {'requestId': str(uuid.uuid4()), 'houseId': 3, 'robotId': 2,
                    'mode': 'SNAPSHOT', 'origin': 'USER', 'captureStatus': 'QUEUED',
                    'claimToken': None, 'media': {'id': 71, 'uploadStatus': 'PENDING'}}
        self.offline = False
        self.claim_lost = False
        self.result_lost = False

    def pending(self):
        if self.offline:
            raise OSError('offline')
        return [copy.deepcopy(self.job)] if self.job['media']['uploadStatus'] != 'AVAILABLE' else []

    def claim(self, identity):
        assert identity == self.job['requestId']
        if self.offline:
            raise OSError('offline')
        self.job['captureStatus'] = 'CAPTURING'
        self.job['claimToken'] = self.job['claimToken'] or str(uuid.uuid4())
        if self.claim_lost:
            self.claim_lost = False
            raise OSError('claim response lost')
        return copy.deepcopy(self.job)

    def result(self, identity, body):
        if self.offline:
            raise OSError('offline')
        assert identity == self.job['requestId'] and body['claimToken'] == self.job['claimToken']
        self.job['captureStatus'] = body['status']
        if body['status'] == 'LOCAL_READY':
            manifest = {key: body[key] for key in ('mimeType', 'sizeBytes', 'sha256')}
            assert self.job.get('localManifest', manifest) == manifest
            self.job['localManifest'] = manifest
        if self.result_lost:
            self.result_lost = False
            raise OSError('result response lost')
        return copy.deepcopy(self.job)


class Uploader:
    def __init__(self, api):
        self.api, self.calls, self.charges = api, [], 0
        self.response_lost = False

    def upload(self, identity, path, mime):
        if self.api.offline:
            raise OSError('offline')
        assert identity == self.api.job['media']['id']
        assert path.read_bytes() == JPEG and mime == 'image/jpeg'
        self.calls.append((identity, path.read_bytes()))
        if self.api.job['media']['uploadStatus'] != 'AVAILABLE':
            self.charges += len(JPEG)
            self.api.job['media']['uploadStatus'] = 'AVAILABLE'
        if self.response_lost:
            self.response_lost = False
            raise OSError('upload response lost after commit')
        return {'upload_status': 'AVAILABLE'}


@pytest.fixture
def rig(tmp_path):
    clock, api, camera = Clock(), Api(), Camera()
    store = LocalMediaStore(tmp_path)
    journal = MediaJournal(tmp_path, clock)
    uploader = Uploader(api)
    processed = []

    def ai(identity, path):
        processed.append((identity, path.read_bytes()))
        return {'status': 'COMPLETED'}

    runtime = CaptureRuntime(api, journal, store, camera, uploader, ai)
    value = SimpleNamespace(clock=clock, api=api, camera=camera, store=store, journal=journal,
                            uploader=uploader, ai=ai, processed=processed, runtime=runtime,
                            identity=api.job['requestId'])
    yield value
    value.journal.close()


def restart(rig):
    rig.journal.close()
    rig.journal = MediaJournal(rig.store.root, rig.clock)
    rig.runtime = CaptureRuntime(rig.api, rig.journal, rig.store, rig.camera, rig.uploader, rig.ai)


def test_jpeg_lifecycle_has_three_independent_states_and_never_unlinks_after_upload(rig):
    rig.runtime.tick()
    rig.runtime.tick()
    job = rig.journal.get(rig.identity)
    assert (job['capture_state'], job['ai_state'], job['upload_state']) == ('LOCAL_READY', 'COMPLETED', 'AVAILABLE')
    assert rig.camera.calls == len(rig.processed) == len(rig.uploader.calls) == 1
    assert rig.processed[0][1] == rig.store.path(rig.identity).read_bytes() == JPEG
    assert rig.uploader.charges == len(JPEG)
    assert not list(rig.store.objects.glob('*.part'))


def test_cooperative_shutdown_keeps_published_file_and_stops_new_work(rig):
    running = [True]
    original = rig.camera.fresh_jpeg
    def stop_after_capture(**kwargs):
        running[0] = False
        return original(**kwargs)
    rig.camera.fresh_jpeg = stop_after_capture
    rig.runtime.keep_running = lambda: running[0]
    rig.runtime.tick()
    job = rig.journal.get(rig.identity)
    assert job['capture_state'] == 'LOCAL_READY'
    assert job['ai_state'] == job['upload_state'] == 'PENDING'
    assert rig.store.path(rig.identity).exists()
    running[0] = True
    rig.runtime.tick()
    assert rig.camera.calls == 1
    assert rig.journal.get(rig.identity)['upload_state'] == 'AVAILABLE'


def test_progress_is_reported_between_jobs_and_consumer_stages(rig):
    progress = []
    rig.runtime.progress = lambda: progress.append(True)
    rig.runtime.tick()
    assert len(progress) == 5  # poll, capture, AI, upload and retention check


@pytest.mark.parametrize('lost', ['claim_lost', 'result_lost'])
def test_response_loss_retries_same_request_without_new_capture(rig, lost):
    setattr(rig.api, lost, True)
    rig.runtime.tick()
    restart(rig)
    rig.clock.now += 400
    rig.runtime.tick()
    assert rig.camera.calls == 1
    assert rig.journal.get(rig.identity)['upload_state'] == 'AVAILABLE'


def test_lost_upload_response_then_restart_retries_same_bytes_and_charges_once(rig):
    rig.uploader.response_lost = True
    rig.runtime.tick()
    assert rig.journal.get(rig.identity)['upload_state'] == 'RETRY'
    assert rig.store.path(rig.identity).exists()
    restart(rig)
    rig.clock.now += 400
    rig.runtime.tick()
    assert rig.camera.calls == 1 and len(rig.uploader.calls) == 2
    assert rig.uploader.calls[0] == rig.uploader.calls[1]
    assert rig.uploader.charges == len(JPEG)
    assert rig.journal.get(rig.identity)['upload_state'] == 'AVAILABLE'


def test_network_loss_does_not_stop_ai_from_reading_existing_local_jpeg(rig):
    rig.runtime.capture.poll()
    rig.runtime.capture.run(rig.identity)
    rig.api.offline = True
    restart(rig)
    rig.runtime.tick()
    job = rig.journal.get(rig.identity)
    assert job['ai_state'] == 'COMPLETED' and job['upload_state'] == 'RETRY'
    assert rig.camera.calls == 1 and rig.processed[0][1] == JPEG
    rig.api.offline = False
    rig.clock.now += 400
    rig.runtime.tick()
    assert rig.journal.get(rig.identity)['upload_state'] == 'AVAILABLE'


@pytest.mark.parametrize('state', ['STARTED', 'UNCERTAIN'])
@pytest.mark.parametrize('part', [False, True])
def test_unknown_capture_is_never_repeated_and_partial_file_is_not_uploaded(rig, state, part):
    rig.runtime.capture.poll()
    remote = rig.api.claim(rig.identity)
    rig.journal.update(rig.identity, capture_state=state, claim_token=remote['claimToken'])
    if part:
        rig.store._part(rig.identity).write_bytes(JPEG[:5])
    restart(rig)
    rig.runtime.tick()
    assert rig.journal.get(rig.identity)['capture_state'] == 'FAILED'
    assert rig.api.job['captureStatus'] == 'FAILED'
    assert rig.camera.calls == len(rig.uploader.calls) == len(rig.processed) == 0


def test_crash_after_rename_before_manifest_commit_adopts_file_without_capture(rig):
    rig.runtime.capture.poll()
    remote = rig.api.claim(rig.identity)
    rig.journal.update(rig.identity, capture_state='STARTED', claim_token=remote['claimToken'])
    rig.store.publish(rig.identity, JPEG)
    restart(rig)
    rig.runtime.tick()
    assert rig.camera.calls == 0 and rig.journal.get(rig.identity)['upload_state'] == 'AVAILABLE'


def test_remote_claim_without_local_journal_is_not_recaptured(rig):
    rig.api.claim(rig.identity)
    rig.runtime.tick()
    rig.runtime.tick()
    assert rig.camera.calls == 0
    assert rig.journal.get(rig.identity)['capture_state'] == 'FAILED'


def test_remote_local_ready_without_ssd_file_is_blocked_not_recaptured(rig):
    rig.api.job.update(captureStatus='LOCAL_READY', claimToken=str(uuid.uuid4()),
                       localManifest={'mimeType': 'image/jpeg', 'sizeBytes': len(JPEG), 'sha256': 'a' * 64})
    rig.runtime.tick()
    assert rig.journal.get(rig.identity)['capture_state'] == 'MISSING'
    assert rig.camera.calls == 0 and not rig.uploader.calls


@pytest.mark.parametrize('state', ['RUNNING', 'UPLOADING'])
def test_restart_recovers_interrupted_ai_and_upload_without_touching_capture(rig, state):
    rig.runtime.tick()
    changes = {'ai_state': state} if state == 'RUNNING' else {'upload_state': state}
    rig.journal.update(rig.identity, **changes)
    restart(rig)
    rig.runtime.tick()
    assert rig.camera.calls == 1
    assert rig.journal.get(rig.identity)['upload_state'] == 'AVAILABLE'
    assert rig.journal.get(rig.identity)['ai_state'] == 'COMPLETED'
    assert rig.uploader.charges == len(JPEG)


def test_modified_canonical_file_blocks_ai_and_upload_after_restart(rig):
    rig.runtime.capture.poll()
    rig.runtime.capture.run(rig.identity)
    rig.store.path(rig.identity).write_bytes(b'\xff\xd8modified\xff\xd9')
    restart(rig)
    rig.runtime.tick()
    assert rig.journal.get(rig.identity)['capture_state'] == 'MISSING'
    assert rig.camera.calls == 1 and not rig.processed and not rig.uploader.calls


def test_disk_full_during_write_does_not_recapture_or_report_available(rig, monkeypatch):
    def full(*args):
        raise OSError(errno.ENOSPC, 'synthetic full disk')

    monkeypatch.setattr(rig.store, 'publish', full)
    rig.runtime.tick()
    restart(rig)
    rig.runtime.tick()
    assert rig.camera.calls == 1
    assert rig.api.job['captureStatus'] == 'FAILED' and not rig.uploader.calls


def test_low_space_pauses_new_capture_but_allows_existing_ai_and_upload(rig):
    rig.runtime.capture.poll()
    rig.runtime.capture.run(rig.identity)
    rig.store.disk_usage = lambda root: SimpleNamespace(free=9, total=100)
    other = copy.deepcopy(rig.api.job)
    other.update(requestId=str(uuid.uuid4()), captureStatus='QUEUED')
    other['media']['id'] = 72
    rig.journal.accept(other)
    rig.runtime.tick()
    assert rig.camera.calls == 1
    assert rig.journal.get(other['requestId'])['capture_state'] == 'RECEIVED'
    assert rig.journal.get(rig.identity)['upload_state'] == 'AVAILABLE'


def test_retention_starts_after_both_finish_and_waits_for_readers(rig):
    rig.runtime.tick()
    rig.clock.now += MediaRecovery.MIN_RETENTION - 1
    assert not rig.runtime.recovery.cleanup(rig.identity)
    rig.clock.now += 2
    with rig.store.read(rig.identity, rig.journal.get(rig.identity)['manifest']):
        assert not rig.runtime.recovery.cleanup(rig.identity)
        assert rig.store.path(rig.identity).exists()
    assert rig.runtime.recovery.cleanup(rig.identity)
    assert rig.journal.get(rig.identity)['capture_state'] == 'DELETED'
    assert not rig.store.path(rig.identity).exists()
    restart(rig)
    rig.runtime.tick()
    assert rig.camera.calls == 1 and rig.uploader.charges == len(JPEG)


@pytest.mark.parametrize('already_unlinked', [False, True])
def test_restart_finishes_journaled_delete_idempotently(rig, already_unlinked):
    rig.runtime.tick()
    rig.clock.now += MediaRecovery.MIN_RETENTION + 1
    rig.journal.update(rig.identity, capture_state='DELETING')
    if already_unlinked:
        rig.store.path(rig.identity).unlink()
    restart(rig)
    rig.runtime.tick()
    assert rig.journal.get(rig.identity)['capture_state'] == 'DELETED'
    assert not rig.store.path(rig.identity).exists()
    assert rig.camera.calls == 1 and rig.uploader.charges == len(JPEG)


def test_retention_waits_seven_days_after_the_later_consumer_finishes(rig):
    rig.runtime.tick()
    rig.journal.update(rig.identity, upload_finished_at=rig.clock.now + 2 * 86400)
    rig.clock.now += MediaRecovery.MIN_RETENTION + 1
    assert not rig.runtime.recovery.cleanup(rig.identity)
    rig.clock.now += 2 * 86400
    assert rig.runtime.recovery.cleanup(rig.identity)


@pytest.mark.parametrize('ai,upload', [('RETRY', 'AVAILABLE'), ('RUNNING', 'AVAILABLE'),
                                      ('COMPLETED', 'RETRY')])
def test_retention_never_deletes_unfinished_consumers(rig, ai, upload):
    rig.runtime.tick()
    rig.journal.update(rig.identity, ai_state=ai, upload_state=upload)
    rig.clock.now += 30 * 86400
    assert not rig.runtime.recovery.cleanup(rig.identity)
    assert rig.store.path(rig.identity).exists()


def test_ai_transient_error_is_not_terminal_but_explicit_conclusion_is(rig):
    rig.runtime.capture.poll()
    rig.runtime.capture.run(rig.identity)

    def broken(identity, path):
        raise OSError('model not ready')

    ai = MediaAiWorker(rig.journal, rig.store, broken)
    ai.run(rig.identity)
    assert rig.journal.get(rig.identity)['ai_state'] == 'RETRY'

    def concluded(identity, path):
        raise TerminalAiError('invalid image for processor')

    ai.processor = concluded
    rig.clock.now += 400
    ai.run(rig.identity)
    assert rig.journal.get(rig.identity)['ai_state'] == 'FAILED_TERMINAL'


@pytest.mark.parametrize('result', [None, {}, [], 'ok'])
def test_missing_or_invalid_ai_result_never_becomes_retention_eligible(rig, result):
    rig.runtime.capture.poll()
    rig.runtime.capture.run(rig.identity)
    MediaAiWorker(rig.journal, rig.store, lambda identity, path: result).run(rig.identity)
    assert rig.journal.get(rig.identity)['ai_state'] == 'RETRY'


@pytest.mark.skipif(os.name == 'nt', reason='POSIX directory permissions')
def test_journal_root_must_not_expose_claim_tokens_to_other_users(tmp_path):
    root = tmp_path / 'public'
    root.mkdir(mode=0o755)
    with pytest.raises(ValueError, match='must be private'):
        LocalMediaStore(root)


def test_store_never_overwrites_existing_jpeg_or_exposes_part(rig):
    manifest = rig.store.publish(rig.identity, JPEG)
    with pytest.raises(FileExistsError):
        rig.store.publish(rig.identity, b'\xff\xd8different\xff\xd9')
    assert rig.store.inspect(rig.identity) == manifest


def test_root_has_one_process_owner_and_backend_identity_is_fixed(rig):
    lock = StorageRootLock(rig.store.root)
    try:
        with pytest.raises(RuntimeError, match='Another capture process'):
            StorageRootLock(rig.store.root)
    finally:
        lock.close()
    rig.journal.bind_backend('https://example.test', 2)
    rig.journal.bind_backend('https://example.test', 2)
    with pytest.raises(ValueError, match='different Backend'):
        rig.journal.bind_backend('https://example.test', 3)


def test_ssd_preflight_does_not_fall_back_to_system_disk(tmp_path):
    with pytest.raises(ValueError, match='SSD mount is missing'):
        validate_ssd(tmp_path / 'media', tmp_path)


def test_store_fails_closed_if_device_changes_during_runtime(rig):
    rig.store._device = -1
    with pytest.raises(OSError, match='filesystem changed'):
        rig.store.publish(rig.identity, JPEG)
    assert not rig.store.path(rig.identity).exists()


@pytest.mark.skipif(os.name == 'nt', reason='Linux symlink permissions and SSD semantics')
def test_store_rejects_symlink_root_and_object(rig, tmp_path):
    alias = tmp_path / 'alias'
    alias.symlink_to(rig.store.objects, target_is_directory=True)
    with pytest.raises(ValueError, match='symlinks'):
        LocalMediaStore(alias)
    outside = tmp_path / 'outside.jpg'
    outside.write_bytes(JPEG)
    rig.store.path(rig.identity).symlink_to(outside)
    with pytest.raises(FileNotFoundError):
        rig.store.inspect(rig.identity)


@pytest.mark.skipif(os.name == 'nt', reason='SIGKILL and Linux fsync acceptance')
def test_real_process_death_after_rename_recovers_committed_file(rig):
    rig.runtime.capture.poll()
    remote = rig.api.claim(rig.identity)
    rig.journal.update(rig.identity, capture_state='STARTED', claim_token=remote['claimToken'])
    code = '''
import os, signal, sys
from robot_agent.media.local_media_store import LocalMediaStore
store = LocalMediaStore(sys.argv[1])
store.publish(sys.argv[2], bytes.fromhex(sys.argv[3]))
os.kill(os.getpid(), signal.SIGKILL)
'''
    child = subprocess.run([sys.executable, '-c', code, str(rig.store.root), rig.identity, JPEG.hex()],
                           timeout=10, check=False)
    assert child.returncode == -signal.SIGKILL
    restart(rig)
    rig.runtime.tick()
    assert rig.camera.calls == 0
    assert rig.journal.get(rig.identity)['upload_state'] == 'AVAILABLE'


@pytest.mark.skipif(os.name == 'nt', reason='Linux cross-process flock')
def test_second_process_cannot_own_same_storage_root(rig):
    lock = StorageRootLock(rig.store.root)
    try:
        child = subprocess.run([sys.executable, '-c', '''
import sys
from robot_agent.media.local_media_store import StorageRootLock
try:
    StorageRootLock(sys.argv[1])
except RuntimeError:
    sys.exit(23)
sys.exit(0)
''', str(rig.store.root)], timeout=10, check=False)
        assert child.returncode == 23
    finally:
        lock.close()
