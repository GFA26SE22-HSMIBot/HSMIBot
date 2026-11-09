"""AI consumes immutable local bytes even when the VPS is unreachable."""

import json


class TerminalAiError(RuntimeError):
    """Processor explicitly concluded that this file cannot be processed."""


class LocalFaceProcessor:
    """Existing Pi SCRFD subprocess; detection only, no recognition or Backend call."""

    def __init__(self, detector):
        self.detector = detector

    def __call__(self, identity, path):
        return {'processor': 'scrfd-local', 'detections': self.detector.detect(path.read_bytes())}


class MediaAiWorker:
    def __init__(self, journal, store, processor):
        self.journal, self.store, self.processor = journal, store, processor

    def run(self, identity):
        job = self.journal.get(identity)
        if (job['capture_state'] != 'LOCAL_READY' or job['ai_state'] not in ('PENDING', 'RETRY')
                or self.journal.clock() < job['ai_next']):
            return
        attempts = job['ai_attempts'] + 1
        self.journal.update(identity, ai_state='RUNNING', ai_attempts=attempts)
        try:
            with self.store.read(identity, job['manifest']) as path:
                result = self.processor(identity, path)
                if not isinstance(result, dict) or not result:
                    raise ValueError('AI_RESULT_INVALID')
                # Bound private results and reject NaN/unserializable objects before marking success.
                if len(json.dumps(result, allow_nan=False).encode()) > 262144:
                    raise TerminalAiError('AI_RESULT_TOO_LARGE')
            self.journal.update(identity, ai_state='COMPLETED', ai_result=result,
                                ai_finished_at=self.journal.clock(), ai_error=None)
        except TerminalAiError:
            self.journal.update(identity, ai_state='FAILED_TERMINAL', ai_error='AI_FAILED_TERMINAL',
                                ai_finished_at=self.journal.clock())
        except Exception:
            # Model unavailable and crashes never become a retention-eligible terminal failure.
            self.journal.update(identity, ai_state='RETRY', ai_error='AI_PROCESSING_RETRY',
                                ai_next=self.journal.clock() + min(300, 2 ** min(attempts, 8)))
