"""Read-only startup checks and a passive heartbeat for managed FULL capture."""

import os
from pathlib import Path
import threading
import time

from robot_agent.adapters.media_upload import MediaUploader
from robot_agent.media.local_media_store import validate_ssd

STATUS_TOPIC = '/media/capture/status'


def enabled(environ=None):
    environ = os.environ if environ is None else environ
    value = environ.get('HSMIBOT_CAPTURE_ENABLED', 'false')
    if value not in ('true', 'false'):
        raise ValueError('HSMIBOT_CAPTURE_ENABLED must be true or false')
    return value == 'true'


def preflight(environ=None):
    """No HTTP, ROS, camera, journal, directories or lock files are created."""
    env = os.environ if environ is None else environ
    if not enabled(env):
        return False
    root, mount = env.get('HSMIBOT_CAPTURE_ROOT'), env.get('HSMIBOT_CAPTURE_SSD_MOUNT')
    if not root or not mount:
        raise ValueError('Explicit capture SSD mount/root required')
    validate_ssd(root, mount)
    root = Path(root)
    if not root.is_dir() or root.stat().st_mode & 0o077 or not os.access(root, os.R_OK | os.W_OK | os.X_OK):
        raise ValueError('Provision a private writable capture root (0700) on SSD')
    for name in ('objects', 'journal.sqlite3', '.capture.lock'):
        if (root / name).is_symlink():
            raise ValueError('Capture storage entries must not be symlinks')
    if root.stat().st_dev != Path(mount).stat().st_dev:
        raise ValueError('Capture root must be on the configured SSD')
    if env.get('HSMIBOT_CAPTURE_AI', 'scrfd') not in ('scrfd', 'disabled'):
        raise ValueError('HSMIBOT_CAPTURE_AI must be scrfd or disabled')
    try:
        interval = float(env.get('HSMIBOT_CAPTURE_POLL_SECONDS', '5'))
        if not 1 <= interval <= 60:
            raise ValueError()
    except (TypeError, ValueError):
        raise ValueError('Capture polling interval must be 1..60 seconds') from None
    if MediaUploader.from_env(env, attempts=1) is None:
        raise ValueError('Capture uploader configuration required')
    return True


class RuntimeHealth:
    """A live ROS timer must not disguise a stalled worker loop or missing SSD."""

    def __init__(self, clock=time.monotonic):
        self.clock, self._lock = clock, threading.Lock()
        self._last = clock()

    def progressed(self):
        with self._lock:
            self._last = self.clock()

    def snapshot(self, store):
        with self._lock:
            age = max(0, self.clock() - self._last)
        try:
            state = 'PAUSED_LOW_SPACE' if store.free_fraction() < 0.10 else 'RUNNING'
        except OSError:
            state = 'STORAGE_UNAVAILABLE'
        return dict(schema_version='1.0', state=state, progress_age_seconds=round(age, 3))
