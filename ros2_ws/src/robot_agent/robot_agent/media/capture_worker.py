"""Claim and capture a JPEG once; no workflow or StepResult is involved."""

from robot_agent.media.capture_api_client import CaptureApiError


class CaptureWorker:
    def __init__(self, api, journal, store, camera):
        self.api, self.journal, self.store, self.camera = api, journal, store, camera

    def poll(self):
        for remote in self.api.pending():
            # Video stays on the Backend queue for a future compatible worker.
            if remote['mode'] == 'SNAPSHOT':
                self.journal.accept(remote)

    def run(self, identity):
        job = self.journal.get(identity)
        if job['capture_state'] not in ('RECEIVED', 'CLAIMED'):
            return
        # Check before claim/camera; never sacrifice old files to make room.
        if self.store.free_fraction() < 0.10:
            return
        if job['capture_state'] == 'RECEIVED':
            remote = self.api.claim(identity)
            self.journal.accept(remote)  # Detect a changed Media/House binding.
            if remote['captureStatus'] != 'CAPTURING':
                raise CaptureApiError('CAPTURE_CLAIM_STATE_CONFLICT')
            job = self.journal.update(identity, capture_state='CLAIMED', claim_token=remote['claimToken'])
        # A durable intent means recovery will NEVER call the camera again for this ID.
        self.journal.update(identity, capture_state='STARTED')
        try:
            jpeg = self.camera.fresh_jpeg(timeout_seconds=5.0)['jpeg']
            manifest = self.store.publish(identity, jpeg)
        except Exception:
            # The file may already have been renamed. Recovery inspects it before deciding.
            self.journal.update(identity, capture_state='UNCERTAIN', error_code='CAPTURE_OUTCOME_UNKNOWN')
            return
        self.journal.update(identity, capture_state='LOCAL_READY', manifest=manifest,
                            local_ready_at=self.journal.clock(), error_code=None)
