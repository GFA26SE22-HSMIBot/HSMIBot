import json
import threading
from datetime import datetime, timedelta, timezone
from types import SimpleNamespace
from unittest.mock import Mock

from robot_mqtt_gateway.fire_alarm import FireAlarmController
from robot_mqtt_gateway.full_transport import FullMqttTransport


class FakeProcess:
    def __init__(self):
        self.running = True

    def poll(self):
        return None if self.running else 0

    def terminate(self):
        self.running = False

    def wait(self, timeout=None):
        return 0


def test_fire_event_starts_once_and_rejects_replay(monkeypatch, tmp_path):
    sound = tmp_path / 'fire_alarm.wav'
    sound.write_bytes(b'RIFF')
    processes = []

    def popen(*args, **kwargs):
        processes.append(FakeProcess())
        return processes[-1]

    monkeypatch.setattr('robot_mqtt_gateway.fire_alarm.subprocess.Popen', popen)
    alarm = FireAlarmController(1, sound)
    event = dict(eventId='event-1', episodeId='episode-1', eventType='FIRE_DETECTED',
                 source='AI_SERVICE', robotId=1,
                 detectedAt=datetime.now(timezone.utc).isoformat())
    try:
        assert alarm.handle(json.dumps(event).encode(), qos=1, retained=False)
        assert alarm.is_playing()
        assert not alarm.handle(json.dumps(event).encode(), qos=1, retained=False)
        event['eventId'] = 'event-2'
        assert not alarm.handle(json.dumps(event).encode(), qos=1, retained=False)
        alarm.stop()
        assert not alarm.is_playing()
        event['episodeId'] = 'episode-2'
        assert alarm.handle(json.dumps(event).encode(), qos=1, retained=False)
        assert len(processes) == 2
    finally:
        alarm.shutdown()


def test_fire_event_validation(monkeypatch, tmp_path):
    sound = tmp_path / 'fire_alarm.wav'
    sound.write_bytes(b'RIFF')
    monkeypatch.setattr('robot_mqtt_gateway.fire_alarm.subprocess.Popen',
                        lambda *args, **kwargs: FakeProcess())
    alarm = FireAlarmController(1, sound)
    event = dict(eventId='event-1', episodeId='episode-1', eventType='FIRE_DETECTED',
                 source='AI_SERVICE', robotId=1,
                 detectedAt=datetime.now(timezone.utc).isoformat())
    try:
        for changed in (dict(robotId=2), dict(eventType='SMOKE_DETECTED'),
                        dict(detectedAt=(datetime.now(timezone.utc) - timedelta(seconds=11)).isoformat())):
            assert not alarm.handle(json.dumps({**event, **changed}).encode(), qos=1, retained=False)
        assert not alarm.handle(json.dumps(event).encode(), qos=1, retained=True)
        assert not alarm.handle(json.dumps(event).encode(), qos=0, retained=False)
        assert not alarm.is_playing()
    finally:
        alarm.shutdown()


def test_emergency_mqtt_callback_bypasses_mission_queue():
    alarm = Mock()
    transport = FullMqttTransport.__new__(FullMqttTransport)
    transport.topics = {'EMERGENCY': 'hsmibot/v2/robots/hsmibot/emergency/events'}
    transport.connected = True
    transport.gate = threading.RLock()
    transport.fire_alarm = alarm
    client = Mock()
    msg = SimpleNamespace(topic=transport.topics['EMERGENCY'], qos=1, retain=False,
                          payload=b'{"eventId":"one"}', mid=42)
    transport.on_message(client, None, msg)
    alarm.handle.assert_called_once_with(msg.payload, qos=1, retained=False)
    client.ack.assert_called_once_with(42, 1)


def test_alarm_timer_stops_its_own_playback(monkeypatch, tmp_path):
    sound = tmp_path / 'fire_alarm.wav'
    sound.write_bytes(b'RIFF')
    process = FakeProcess()
    timers = []

    class Timer:
        def __init__(self, delay, callback, args):
            assert delay >= 15
            self.callback, self.args = callback, args
            timers.append(self)

        def start(self):
            pass

        def cancel(self):
            pass

    monkeypatch.setattr('robot_mqtt_gateway.fire_alarm.subprocess.Popen', lambda *a, **kw: process)
    monkeypatch.setattr('robot_mqtt_gateway.fire_alarm.threading.Timer', Timer)
    alarm = FireAlarmController(1, sound)
    assert alarm.start('event-1', 'episode-1')
    timers[0].callback(*timers[0].args)
    assert not process.running
    assert not alarm.is_playing()
