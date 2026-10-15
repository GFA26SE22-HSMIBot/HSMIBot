"""Optional pinned WSS adapter. No proxy, redirects, or payload/header logging."""

from contextlib import asynccontextmanager
import logging
import ssl

from robot_gateway.realtime_protocol import SUBPROTOCOL


class TransportError(RuntimeError):
    def __init__(self, code, blocked=False):
        super().__init__(code)
        self.code, self.blocked = code, blocked


class WssTransport:
    @asynccontextmanager
    async def connect(self, config, token):
        from importlib.metadata import version, PackageNotFoundError
        try:
            installed = version('websockets')
        except PackageNotFoundError as exc:
            raise TransportError('WSS_DEPENDENCY_MISSING', blocked=True) from exc
        if installed != '16.1.1':
            raise TransportError('WSS_DEPENDENCY_VERSION', blocked=True)
        from websockets.asyncio.client import connect
        from websockets.exceptions import InvalidStatus, InvalidHandshake

        class NoRedirect(connect):
            def process_redirect(self, exc):
                if isinstance(exc, InvalidStatus) and 300 <= exc.response.status_code < 400:
                    return TransportError('REDIRECT_FORBIDDEN', blocked=True)
                return exc

        silent = logging.Logger('robot_gateway.wss.silent', level=logging.CRITICAL + 1)
        silent.propagate = False
        silent.addHandler(logging.NullHandler())
        try:
            context = ssl.create_default_context(cafile=config.realtime_ca_file or None)
            async with NoRedirect(
                config.realtime_url, ssl=context, proxy=None,
                subprotocols=[SUBPROTOCOL], additional_headers={'Authorization': 'Bearer ' + token},
                compression=None, max_size=config.realtime_max_message_bytes,
                max_queue=16, write_limit=32768, logger=silent,
                open_timeout=config.realtime_connect_timeout,
                close_timeout=config.realtime_close_timeout,
                ping_interval=max(1, config.realtime_heartbeat_interval * 1.5),
                ping_timeout=config.realtime_ack_timeout,
            ) as socket:
                if socket.subprotocol != SUBPROTOCOL:
                    raise TransportError('SUBPROTOCOL_REJECTED', blocked=True)
                yield socket
        except ssl.SSLCertVerificationError as exc:
            raise TransportError('TLS_VERIFICATION_FAILED', blocked=True) from exc
        except (FileNotFoundError, PermissionError, ssl.SSLError) as exc:
            raise TransportError('TLS_CONFIGURATION_FAILED', blocked=True) from exc
        except InvalidStatus as exc:
            status = exc.response.status_code
            raise TransportError('AUTH_REJECTED' if status in (401, 403) else 'HANDSHAKE_REJECTED',
                                 blocked=status in (400, 401, 403, 404, 426)) from exc
        except InvalidHandshake as exc:
            raise TransportError('HANDSHAKE_REJECTED', blocked=True) from exc
