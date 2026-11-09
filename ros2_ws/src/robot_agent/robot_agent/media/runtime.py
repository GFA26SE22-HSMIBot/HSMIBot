"""One storage owner coordinating independently journaled capture/AI/upload work."""

from robot_agent.media.capture_worker import CaptureWorker
from robot_agent.media.media_ai_worker import MediaAiWorker
from robot_agent.media.media_upload_worker import MediaUploadWorker
from robot_agent.media.media_recovery import MediaRecovery


class CaptureRuntime:
    def __init__(self, api, journal, store, camera, uploader, processor, log=lambda message: None,
                 keep_running=lambda: True, progress=lambda: None):
        self.journal, self.store, self.log = journal, store, log
        self.keep_running = keep_running
        self.progress = progress
        self.capture = CaptureWorker(api, journal, store, camera)
        self.ai = MediaAiWorker(journal, store, processor) if processor else None
        self.upload = MediaUploadWorker(api, journal, store, uploader)
        self.recovery = MediaRecovery(journal, store)
        self.recovery.recover_all()

    def _safe(self, operation):
        try:
            operation()
        except Exception:
            # Never print upstream bodies, credentials, paths, biometric results or raw exceptions.
            self.log('MEDIA_OPERATION_RETRY; journal retained')
        finally:
            self.progress()

    def tick(self):
        if not self.keep_running():
            return
        free = self.store.free_fraction()
        if free < 0.20:
            self.log('SSD_CAPTURE_PAUSED' if free < 0.10 else 'SSD_SPACE_WARNING')
        # Poll failure must not prevent processing files already on the SSD.
        self._safe(self.capture.poll)
        ids = [job['request_id'] for job in self.journal.jobs()]
        for identity in ids:
            if not self.keep_running():
                return
            if self.journal.get(identity)['capture_state'] in ('STARTED', 'UNCERTAIN', 'REMOTE_READY'):
                self._safe(lambda: self.recovery.reconcile(identity))
            self._safe(lambda: self.capture.run(identity))
        for identity in ids:
            if not self.keep_running():
                return
            if self.ai:
                self._safe(lambda: self.ai.run(identity))
        for identity in ids:
            if not self.keep_running():
                return
            self._safe(lambda: self.upload.run(identity))
        for identity in ids:
            if not self.keep_running():
                return
            self._safe(lambda: self.recovery.cleanup(identity))
