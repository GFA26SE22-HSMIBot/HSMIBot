"""Durability and dedupe for the face-triggered local-to-VPS bridge."""

import hashlib
import uuid

import pytest

from robot_agent.media.face_capture import FaceCapture
from robot_agent.media.local_media_store import LocalMediaStore
from robot_agent.media.media_journal import MediaJournal


JPEG = b'\xff\xd8face-trigger-test\xff\xd9'


class Api:
    def __init__(self):
        self.jobs = {}
        self.calls = []
        self.lose_create_response = False

    def create(self, identity):
        self.calls.append(identity)
        self.jobs.setdefault(identity, {'requestId': identity, 'houseId': 4, 'robotId': 9,
                                      'origin': 'ROBOT', 'mode': 'SNAPSHOT',
                                      'captureStatus': 'QUEUED', 'media': {'id': 81}})
        if self.lose_create_response:
            self.lose_create_response = False
            raise OSError('response lost after commit')
        return dict(self.jobs[identity])

    def claim(self, identity):
        self.jobs[identity].update(captureStatus='CAPTURING', claimToken=str(uuid.uuid4()))
        return dict(self.jobs[identity])

    def result(self, identity, body):
        self.jobs[identity]['captureStatus'] = 'LOCAL_READY'
        return dict(self.jobs[identity])


class Uploader:
    def __init__(self):
        self.calls = []
        self.fail = False

    def upload(self, media_id, path, mime):
        self.calls.append((media_id, path.read_bytes(), mime))
        if self.fail:
            raise OSError('offline')
        return {'upload_status': 'AVAILABLE'}


@pytest.fixture
def setup(tmp_path):
    tmp_path.chmod(0o700)
    api, uploader = Api(), Uploader()
    journal, store = MediaJournal(tmp_path), LocalMediaStore(tmp_path)
    now = [1000.0]
    worker = FaceCapture(api, journal, store, uploader, clock=lambda: now[0])
    yield worker, journal, store, api, uploader, now
    journal.close()


def trigger(worker):
    assert worker.observe(JPEG, 1) is None
    return worker.observe(JPEG, 1)


def test_no_face_or_single_frame_does_not_capture(setup):
    worker, _, _, _, _, _ = setup
    for _ in range(8):
        assert worker.observe(JPEG, 0) is None
    worker.observe(JPEG, 1)
    worker.observe(JPEG, 0)
    worker.observe(JPEG, 1)
    assert worker.events() == []


def test_exact_detected_jpeg_reaches_available(setup):
    worker, journal, store, api, uploader, _ = setup
    identity = trigger(worker)
    assert store.path(identity).read_bytes() == JPEG
    worker.pump()
    job = journal.get(identity)
    assert job['upload_state'] == 'AVAILABLE'
    assert job['manifest']['sha256'] == hashlib.sha256(JPEG).hexdigest()
    assert uploader.calls == [(81, JPEG, 'image/jpeg')]
    assert worker.events()[0][1] == 'DONE'
    for _ in range(20):
        assert worker.observe(JPEG, 2) is None
    worker.pump()
    assert len(api.jobs) == len(uploader.calls) == 1


def test_registration_response_loss_restart_keeps_uuid_and_bytes(setup):
    worker, journal, store, api, uploader, now = setup
    identity = trigger(worker)
    api.lose_create_response = True
    with pytest.raises(OSError):
        worker.pump()
    recovered = FaceCapture(api, journal, store, uploader, clock=lambda: now[0])
    recovered.pump()
    assert api.calls == [identity, identity]
    assert len(api.jobs) == 1
    assert uploader.calls == [(81, JPEG, 'image/jpeg')]
    assert recovered.observe(JPEG, 1) is None


def test_upload_retry_preserves_file_id_and_quota_contract(setup):
    worker, journal, store, api, uploader, _ = setup
    identity = trigger(worker)
    uploader.fail = True
    worker.pump()
    assert journal.get(identity)['upload_state'] == 'RETRY'
    assert store.path(identity).read_bytes() == JPEG
    for _ in range(5):
        worker.observe(JPEG, 0)
    assert trigger(worker) is None  # Pending upload blocks another capture.
    uploader.fail = False
    journal.update(identity, upload_next=0)
    worker.pump()
    assert uploader.calls == [(81, JPEG, 'image/jpeg')] * 2
    assert len(api.jobs) == 1
    assert journal.get(identity)['upload_state'] == 'AVAILABLE'


def test_recovery_after_rename_inspects_existing_object(setup):
    worker, journal, store, api, uploader, now = setup
    identity = trigger(worker)
    worker._state(identity, 'INTENT')  # Crash after rename, before state update.
    recovered = FaceCapture(api, journal, store, uploader, clock=lambda: now[0])
    recovered.pump()
    assert recovered.events()[0][1] == 'DONE'
    assert uploader.calls[0][1] == JPEG


def test_missing_file_is_uncertain_and_never_recaptured(setup):
    worker, _, store, api, uploader, now = setup
    identity = trigger(worker)
    store.path(identity).unlink()
    worker.pump()
    assert worker.events()[0][1] == 'UNCERTAIN'
    now[0] += 100
    for _ in range(5):
        worker.observe(JPEG, 0)
    assert trigger(worker) is None
    assert not api.jobs and not uploader.calls


def test_rearm_requires_absence_and_cooldown(setup):
    worker, _, _, _, _, now = setup
    trigger(worker)
    worker.pump()
    for _ in range(5):
        worker.observe(JPEG, 0)
    assert trigger(worker) is None
    now[0] += 61
    assert worker.observe(JPEG, 1) is not None


def test_low_space_refuses_new_capture(setup):
    worker, _, store, api, _, _ = setup
    store.free_fraction = lambda: 0.09
    assert trigger(worker) is None
    assert worker.events() == [] and not api.jobs
