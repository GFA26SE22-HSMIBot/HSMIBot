"""Local, nonblocking fire siren; independent of the mission executor."""

import json
import logging
import subprocess
import threading
import time
from datetime import datetime, timezone
from pathlib import Path

log = logging.getLogger(__name__)


class FireAlarmController:
    def __init__(self, robot_id, sound_file, device='default', player='aplay'):
        self.robot_id = int(robot_id)
        self.sound_file = Path(sound_file)
        self.device = device
        self.player = player
        self._lock = threading.Lock()
        self._process = None
        self._timer = None
        self._seen = {}
        self._episodes = {}
        self._block_until = 0.0

    def blocks_mission(self):
        with self._lock:
            return time.monotonic() < self._block_until

    def is_playing(self):
        with self._lock:
            return self._process is not None and self._process.poll() is None

    def start(self, event_id, episode_id=None):
        now = time.monotonic()
        with self._lock:
            self._seen = {key: ts for key, ts in self._seen.items() if now - ts < 3600}
            self._episodes = {key: ts for key, ts in self._episodes.items() if now - ts < 60}
            if event_id in self._seen or (episode_id and episode_id in self._episodes):
                return False
            if self._process is not None and self._process.poll() is None:
                return False
            if not self.sound_file.is_file():
                log.error('Fire alarm WAV missing: %s', self.sound_file)
                return False
            if self._timer is not None:
                self._timer.cancel()
            try:
                process = subprocess.Popen(
                    [self.player, '-q', '-D', self.device, str(self.sound_file)],
                    stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                )
            except OSError:
                log.exception('Fire alarm playback failed')
                return False
            self._process = process
            self._seen[event_id] = now
            if episode_id:
                self._episodes[episode_id] = now
            self._timer = threading.Timer(15.2, self._stop_if_current, args=(process,))
            self._timer.daemon = True
            self._timer.start()
            log.info('Fire alarm started event=%s', event_id)
            return True

    def stop(self):
        with self._lock:
            self._stop_locked()

    def _stop_if_current(self, process):
        with self._lock:
            if self._process is process:
                self._stop_locked()

    def _stop_locked(self):
        process, self._process = self._process, None
        timer, self._timer = self._timer, None
        if timer is not None:
            timer.cancel()
        if process is not None and process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=1)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=1)

    def shutdown(self):
        self.stop()

    def handle(self, raw, *, qos, retained):
        if qos != 1 or retained or len(raw) > 4096:
            return False
        try:
            event = json.loads(raw)
            detected = datetime.fromisoformat(event['detectedAt'].replace('Z', '+00:00'))
            age = (datetime.now(timezone.utc) - detected).total_seconds()
            if (event.get('eventType') != 'FIRE_DETECTED' or
                    event.get('source') != 'AI_SERVICE' or
                    type(event.get('robotId')) is not int or event['robotId'] != self.robot_id or
                    not isinstance(event.get('eventId'), str) or not 1 <= len(event['eventId']) <= 128 or
                    not isinstance(event.get('episodeId'), str) or not 1 <= len(event['episodeId']) <= 128 or
                    detected.tzinfo is None or age < -5 or age > 10):
                return False
        except (ValueError, TypeError, KeyError, AttributeError, UnicodeError):
            return False
        with self._lock:
            self._block_until = time.monotonic() + 30
        return self.start(event['eventId'], event['episodeId'])
