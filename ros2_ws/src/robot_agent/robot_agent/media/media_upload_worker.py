"""Replay immutable local result/upload until Backend confirms the same bytes AVAILABLE."""


class MediaUploadWorker:
    def __init__(self, api, journal, store, uploader):
        self.api, self.journal, self.store, self.uploader = api, journal, store, uploader

    def run(self, identity):
        job = self.journal.get(identity)
        if job['capture_state'] == 'FAILED':
            if not job['reported'] and job['claim_token']:
                self.api.result(identity, {'claimToken': job['claim_token'], 'status': 'FAILED',
                                           'errorCode': job['error_code']})
                self.journal.update(identity, reported=True, upload_state='NOT_POSSIBLE')
            return
        if (job['capture_state'] != 'LOCAL_READY' or job['upload_state'] == 'AVAILABLE'
                or self.journal.clock() < job['upload_next']):
            return
        attempts = job['upload_attempts'] + 1
        self.journal.update(identity, upload_state='UPLOADING', upload_attempts=attempts)
        try:
            with self.store.read(identity, job['manifest']) as path:
                if not job['reported']:
                    response = self.api.result(identity, dict(job['manifest'], claimToken=job['claim_token'],
                                                             status='LOCAL_READY'))
                    if (response['captureStatus'] != 'LOCAL_READY'
                            or response['media']['id'] != job['media_id']):
                        raise ValueError('Unconfirmed local result')
                    self.journal.update(identity, reported=True)
                # MediaUploader verifies ID, AVAILABLE, MIME, size and SHA-256 in the response.
                result = self.uploader.upload(job['media_id'], path, job['manifest']['mimeType'])
                if result.get('upload_status') != 'AVAILABLE':
                    raise ValueError('Unconfirmed upload')
            self.journal.update(identity, upload_state='AVAILABLE', upload_error=None,
                                upload_finished_at=self.journal.clock())
        except Exception:
            # No finally-unlink. Same file and Media ID survive every error, including response loss.
            self.journal.update(identity, upload_state='RETRY', upload_error='MEDIA_UPLOAD_RETRY',
                                upload_next=self.journal.clock() + min(300, 2 ** min(attempts, 8)))
