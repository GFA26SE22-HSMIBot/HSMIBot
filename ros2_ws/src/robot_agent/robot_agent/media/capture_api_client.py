"""Bounded authenticated HTTP client for the independent V60 capture contract."""

import json
import urllib.error
import urllib.request

from robot_agent.adapters.media_upload import MediaUploader, MAX_ID
from robot_agent.media.media_journal import request_id


class CaptureApiError(RuntimeError):
    """Safe status only: no credentials, bodies or upstream error text in the journal."""


class CaptureApiClient:
    def __init__(self, base_url, robot_id, key, opener=None):
        # Share the uploader's origin/key validation and redirect/proxy policy.
        validated = MediaUploader(base_url, robot_id, key)
        self.robot_id = robot_id
        self._base = validated._origin + f'/api/gateway/robots/{robot_id}/captures'
        self._key = validated._key
        self._open = opener or validated._open

    def _call(self, method, suffix, body=None):
        encoded = json.dumps(body, allow_nan=False).encode() if body is not None else None
        request = urllib.request.Request(self._base + suffix, data=encoded, method=method,
                                         headers={'X-Robot-Gateway-Key': self._key,
                                                  'Accept': 'application/json',
                                                  'Content-Type': 'application/json'})
        try:
            with self._open(request, timeout=10) as response:
                raw = response.read(1048577)
                if len(raw) > 1048576:
                    raise CaptureApiError('CAPTURE_RESPONSE_TOO_LARGE')
                answer = json.loads(raw)
        except urllib.error.HTTPError as exc:
            code = exc.code
            exc.close()
            raise CaptureApiError(f'CAPTURE_HTTP_{code}') from None
        except (OSError, urllib.error.URLError, ValueError):
            raise CaptureApiError('CAPTURE_API_UNREACHABLE') from None
        if not isinstance(answer, dict) or 'data' not in answer:
            raise CaptureApiError('CAPTURE_RESPONSE_INVALID')
        return answer['data']

    def validate_job(self, job, identity=None):
        try:
            if not isinstance(job, dict) or job.get('robotId') != self.robot_id:
                raise ValueError()
            parsed = request_id(job['requestId'])
            if identity is not None and parsed != request_id(identity):
                raise ValueError()
            media_id = job['media']['id']
            if type(media_id) is not int or not 1 <= media_id <= MAX_ID:
                raise ValueError()
            if type(job['houseId']) is not int or job['houseId'] <= 0:
                raise ValueError()
            if job['mode'] not in ('SNAPSHOT', 'VIDEO') or job['origin'] not in ('USER', 'ROBOT'):
                raise ValueError()
            if job['captureStatus'] not in ('QUEUED', 'CAPTURING', 'LOCAL_READY', 'FAILED', 'CANCELED'):
                raise ValueError()
        except (KeyError, TypeError, ValueError):
            raise CaptureApiError('CAPTURE_RESPONSE_INVALID') from None
        return job

    def pending(self):
        jobs = self._call('GET', '/pending')
        if not isinstance(jobs, list) or len(jobs) > 100:
            raise CaptureApiError('CAPTURE_RESPONSE_INVALID')
        return [self.validate_job(job) for job in jobs]

    def create(self, identity):
        """Reserve a Robot-origin JPEG using a UUID persisted before this call."""
        job = self.validate_job(self._call('POST', '', {
            'requestId': request_id(identity), 'mode': 'SNAPSHOT'}), identity)
        if job['origin'] != 'ROBOT' or job['mode'] != 'SNAPSHOT':
            raise CaptureApiError('CAPTURE_RESPONSE_INVALID')
        return job

    def claim(self, identity):
        job = self.validate_job(self._call('POST', f'/{request_id(identity)}/claim'), identity)
        try:
            request_id(job['claimToken'])
            if job['captureStatus'] not in ('CAPTURING', 'LOCAL_READY'):
                raise ValueError()
        except (KeyError, ValueError):
            raise CaptureApiError('CAPTURE_RESPONSE_INVALID') from None
        return job

    def result(self, identity, body):
        return self.validate_job(self._call('POST', f'/{request_id(identity)}/result', body), identity)
