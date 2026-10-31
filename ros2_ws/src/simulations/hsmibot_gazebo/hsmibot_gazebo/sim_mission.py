"""Drop WAIT then MOVE_TO_POINT into the SIM MQTT loopback inbox. Renews the lease."""

from __future__ import annotations

from datetime import datetime, timedelta, timezone
import json
import os
from pathlib import Path
import time


WAYPOINT = dict(x=-1.145, y=2.3550000000000004, yaw=0.0, timeout_seconds=60,
                frame_id='map', max_speed=0.1)


def utc_z(seconds=30):
    return (datetime.now(timezone.utc) + timedelta(seconds=seconds)).strftime('%Y-%m-%dT%H:%M:%SZ')


def command(command_id, step_id, step_type, action, payload, expires):
    return dict(schemaVersion=2, type='COMMAND', robotId='hsmibot', commandId=command_id,
                missionId=9001, missionStepId=step_id, stepType=step_type, action=action,
                input=payload, expiresAt=expires)


def write_inbox(inbox: Path, value: dict, name: str) -> None:
    path = inbox / ('in-%s.json' % name)
    tmp = path.with_suffix('.tmp')
    tmp.write_text(json.dumps(value, separators=(',', ':')))
    tmp.replace(path)


def wait_result(out: Path, command_id: int, timeout: float) -> dict:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        for path in out.glob('result-*.json'):
            value = json.loads(path.read_text())
            if value.get('type') == 'STEP_RESULT' and value.get('commandId') == command_id:
                return value
        time.sleep(0.05)
    raise TimeoutError('no STEP_RESULT for commandId %s' % command_id)


def main() -> None:
    inbox = Path(os.environ.get('HSMIBOT_SIM_MQTT_DIR', '/tmp/hsmibot-sim-full/inbox'))
    out = inbox / 'out'
    write_inbox(inbox, command(1, 1, 'CONDITION', 'WAIT', {'duration_seconds': 1}, utc_z(30)), 'wait')
    wait = wait_result(out, 1, 15)
    print('WAIT', wait['status'], wait.get('output') or wait.get('error'))
    if wait['status'] != 'SUCCEEDED':
        raise SystemExit(1)
    move = command(2, 2, 'NAVIGATE', 'MOVE_TO_POINT', WAYPOINT, utc_z(90))
    write_inbox(inbox, move, 'nav-0')
    started = time.monotonic()
    seq = 1
    while time.monotonic() - started < 75:
        write_inbox(inbox, move, 'nav-%s' % seq)
        seq += 1
        try:
            result = wait_result(out, 2, 0.2)
            print('MOVE_TO_POINT', result['status'], result.get('output') or result.get('error'))
            raise SystemExit(0 if result['status'] == 'SUCCEEDED' else 1)
        except TimeoutError:
            time.sleep(0.05)
    raise SystemExit('MOVE_TO_POINT produced no result')


if __name__ == '__main__':
    main()
