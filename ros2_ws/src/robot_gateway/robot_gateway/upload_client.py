"""Authenticated HTTPS multipart transfer with bounded reads and memory."""

from datetime import datetime, timezone
from email.utils import parsedate_to_datetime
import http.client
import json
import os
import socket
import ssl
import stat
import threading
import time
from urllib.parse import urlsplit
import uuid


class UploadError(RuntimeError):
    def __init__(self, code, retryable=False, retry_after=0):
        super().__init__(code)
        self.code = code
        self.retryable = retryable
        self.retry_after = retry_after


def read_token(path):
    try:
        fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
        with os.fdopen(fd, 'r', encoding='ascii') as stream:
            info = os.fstat(stream.fileno())
            if (not stat.S_ISREG(info.st_mode) or info.st_uid != os.geteuid()
                    or info.st_mode & 0o077 or info.st_nlink != 1):
                raise UploadError('unsafe_token_file')
            token = stream.read(4097).strip()
        if not token or len(token) > 4096 or any(ord(c) <= 32 or ord(c) >= 127 for c in token):
            raise UploadError('invalid_token_file')
        return token
    except (OSError, UnicodeError) as exc:
        raise UploadError('token_unavailable') from exc


def retry_after_seconds(value, cap):
    try:
        seconds = float(value)
    except (ValueError, TypeError):
        try:
            seconds = (parsedate_to_datetime(value) - datetime.now(timezone.utc)).total_seconds()
        except (ValueError, TypeError, OverflowError):
            return 0
    if not 0 <= seconds <= cap:
        return cap if seconds > cap else 0
    return seconds


class HttpsUploader:
    def __init__(self, config):
        self.config = config

    def upload(self, event, stream, checksum):
        cfg = self.config
        if not cfg.upload_enabled:
            raise UploadError('upload_disabled')
        token = read_token(cfg.token_file)
        u = urlsplit(cfg.upload_url)
        metadata = {k: event[k] for k in ('schema_version', 'robot_id', 'workflow_id',
                                         'step_id', 'media_id', 'mode')}
        capture = dict(event['capture'])
        capture.pop('file_path', None)
        metadata.update(capture=capture, sha256=checksum,
                        size_bytes=capture['size_bytes'],
                        mime_type='image/jpeg' if event['mode'] == 'SNAPSHOT' else 'video/mp4')
        boundary = 'gateway-' + uuid.uuid4().hex
        # Do not put untrusted identifiers in MIME headers.
        filename = 'capture.jpg' if event['mode'] == 'SNAPSHOT' else 'capture.mp4'
        prefix = (
            '--' + boundary + '\r\nContent-Disposition: form-data; name="metadata"\r\n'
            'Content-Type: application/json\r\n\r\n' +
            json.dumps(metadata, separators=(',', ':')) + '\r\n--' + boundary +
            '\r\nContent-Disposition: form-data; name="file"; filename="' + filename +
            '"\r\nContent-Type: ' + metadata['mime_type'] + '\r\n\r\n'
        ).encode('utf-8')
        suffix = ('\r\n--' + boundary + '--\r\n').encode('ascii')
        deadline = time.monotonic() + cfg.total_timeout
        connection = None
        watchdog = None
        try:
            context = ssl.create_default_context(cafile=cfg.ca_file or None)
            connection = http.client.HTTPSConnection(
                u.hostname, u.port, timeout=cfg.connect_timeout, context=context)
            connection.connect()
            transfer_socket = connection.sock

            def expire():
                # Interrupt slow response headers too, not just body reads.
                try:
                    transfer_socket.shutdown(socket.SHUT_RDWR)
                except OSError:
                    pass

            watchdog = threading.Timer(max(0, deadline - time.monotonic()), expire)
            watchdog.daemon = True
            watchdog.start()

            def limit():
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise UploadError('total_timeout', retryable=True)
                connection.sock.settimeout(min(cfg.io_timeout, remaining))

            limit()
            connection.putrequest('POST', u.path or '/')
            connection.putheader('Authorization', 'Bearer ' + token)
            connection.putheader('Idempotency-Key', event['idempotency_key'])
            connection.putheader('Content-Type', 'multipart/form-data; boundary=' + boundary)
            connection.putheader('Content-Length', str(len(prefix) + capture['size_bytes'] + len(suffix)))
            connection.endheaders()
            connection.send(prefix)
            remaining = capture['size_bytes']
            while remaining:
                limit()
                block = stream.read(min(65536, remaining))
                if not block:
                    raise UploadError('file_short_read')
                connection.send(block)
                remaining -= len(block)
            limit()
            connection.send(suffix)
            response = connection.getresponse()
            if response.status not in (200, 201):
                status = response.status
                raise UploadError('http_' + str(status),
                                  retryable=status in (408, 429) or 500 <= status <= 599,
                                  retry_after=retry_after_seconds(
                                      response.getheader('Retry-After'), cfg.backoff_cap))
            body = bytearray()
            # read1 can finish a Connection: close response and release the
            # socket itself. Do not set another timeout on that closed socket.
            while not response.isclosed():
                # HTTPResponse may own the socket after a Connection: close header.
                remaining_time = deadline - time.monotonic()
                if remaining_time <= 0:
                    raise UploadError('total_timeout', retryable=True)
                transfer_socket.settimeout(min(cfg.io_timeout, remaining_time))
                block = response.read1(min(4096, 16385 - len(body)))
                if not block:
                    break
                body.extend(block)
                if len(body) > 16384:
                    raise UploadError('response_too_large')
            try:
                receipt = json.loads(body)
                asset = receipt.get('backend_media_id')
                processing = receipt.get('processing_status')
                if (not isinstance(asset, str) or not 0 < len(asset) <= 512
                        or processing not in ('STORED', 'PROCESSING', 'READY', 'FAILED')
                        or receipt.get('sha256') != checksum
                        or receipt.get('source_media_id') != event['media_id']):
                    raise ValueError('receipt')
            except (ValueError, AttributeError, UnicodeError, RecursionError) as exc:
                raise UploadError('invalid_receipt', retryable=True) from exc
            return {k: receipt[k] for k in ('backend_media_id', 'source_media_id',
                                           'sha256', 'processing_status')}
        except ssl.SSLCertVerificationError as exc:
            raise UploadError('tls_verification_failed') from exc
        except (socket.timeout, OSError, http.client.HTTPException) as exc:
            raise UploadError('network_error', retryable=True) from exc
        finally:
            if watchdog is not None:
                watchdog.cancel()
                watchdog.join()
            if connection is not None:
                connection.close()
