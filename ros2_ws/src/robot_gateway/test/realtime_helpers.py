"""Synthetic protocol helpers. Never initializes a real Robot Agent."""

from dataclasses import replace
import time

from robot_gateway.realtime_protocol import envelope, utc_timestamp, validate


def rt_config(config, tmp_path, **changes):
    token = tmp_path / 'realtime-token'
    token.write_text('fake-realtime-token')
    token.chmod(0o600)
    options = dict(realtime_enabled=True, commands_enabled=True,
        realtime_url='wss://localhost:44443/api/v1/robot/realtime',
        realtime_token_file=str(token), realtime_heartbeat_interval=0.05,
        realtime_ack_timeout=0.1, realtime_token_poll=0.02,
        realtime_connect_timeout=1.0, realtime_close_timeout=0.2,
        realtime_backoff_base=0.02, realtime_backoff_cap=0.05,
        realtime_stable_seconds=0.2, realtime_event_attempts=2)
    options.update(changes)
    return replace(config, **options)


def command(config, ident='command-1', step='step-1', session='session-1', now=None,
            kind='step.dispatch', parent=None, **changes):
    now = time.time() if now is None else now
    body = dict(workflow_id='run-1', step_id=step)
    if kind == 'step.dispatch':
        body.update(type='CONDITION', action='WAIT', params={'duration_seconds': 1})
    body.update(changes)
    return validate(envelope(config, kind, body, session_id=session,
        message_id=ident, correlation_id=parent, timestamp=utc_timestamp(now),
        expires_at=utc_timestamp(now + 20)))


def result(step='step-1', status='SUCCEEDED', **changes):
    data = dict(workflow_id='run-1', step_id=step, status=status,
                output={'action': 'WAIT', 'duration_seconds': 1}, error=None)
    data.update(changes)
    return data
