"""Restart reconciliation and conservative, intent-journaled seven-day local retention."""


class MediaRecovery:
    MIN_RETENTION = 7 * 24 * 60 * 60

    def __init__(self, journal, store):
        self.journal, self.store = journal, store

    def reconcile(self, identity):
        job = self.journal.get(identity)
        state = job['capture_state']
        if state in ('STARTED', 'UNCERTAIN', 'REMOTE_READY', 'LOCAL_READY'):
            try:
                manifest = self.store.inspect(identity)
                if job['manifest'] and any(manifest[k] != job['manifest'].get(k) for k in manifest):
                    raise ValueError('LOCAL_CONTENT_MISMATCH')
            except (OSError, ValueError):
                if state in ('LOCAL_READY', 'REMOTE_READY'):
                    self.journal.update(identity, capture_state='MISSING', error_code='LOCAL_FILE_MISSING_OR_CHANGED')
                else:
                    self.journal.update(identity, capture_state='FAILED', error_code='CAPTURE_OUTCOME_UNKNOWN')
            else:
                self.journal.update(identity, capture_state='LOCAL_READY', manifest=manifest,
                                    local_ready_at=job.get('local_ready_at', self.journal.clock()), error_code=None)
        if job['ai_state'] == 'RUNNING':
            self.journal.update(identity, ai_state='RETRY', ai_next=0)
        if job['upload_state'] == 'UPLOADING':
            self.journal.update(identity, upload_state='RETRY', upload_next=0)
        if state == 'DELETING':
            self.cleanup(identity)

    def recover_all(self):
        for job in self.journal.jobs():
            self.reconcile(job['request_id'])

    def cleanup(self, identity):
        job = self.journal.get(identity)
        if (job['capture_state'] not in ('LOCAL_READY', 'DELETING')
                or job['ai_state'] not in ('COMPLETED', 'FAILED_TERMINAL')
                or job['upload_state'] != 'AVAILABLE'):
            return False
        finished = max(job.get('ai_finished_at', float('inf')),
                       job.get('upload_finished_at', float('inf')))
        if self.journal.clock() - finished < self.MIN_RETENTION:
            return False
        self.journal.update(identity, capture_state='DELETING')
        if not self.store.delete_if_idle(identity):
            return False
        self.journal.update(identity, capture_state='DELETED', deleted_at=self.journal.clock())
        return True
