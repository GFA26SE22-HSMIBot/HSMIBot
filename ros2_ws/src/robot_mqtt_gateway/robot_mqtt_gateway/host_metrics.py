"""Read-only Raspberry Pi host facts for optional TELEMETRY.host.

The telemetry container is read-only and unprivileged. Every source is optional:
a missing file, a permission error or a non-Pi host reports null for that field
instead of inventing a value. Nothing here grants execution authority.
"""

from pathlib import Path
import os
import re
import socket

HOSTNAME = re.compile(r'[A-Za-z0-9][A-Za-z0-9._-]{0,62}')
SERIAL = re.compile(r'[0-9a-f]{8,32}')
MODEL = re.compile(r'[ -~]{1,80}')


def _read(path):
    try:
        return Path(path).read_bytes()
    except (OSError, ValueError):
        return None


def _text(path):
    raw = _read(path)
    if raw is None:
        return None
    return raw.replace(b'\x00', b'').decode('utf-8', 'replace').strip() or None


def _cpuinfo_fields(text):
    fields = {}
    if not text:
        return fields
    for line in text.splitlines():
        if ':' not in line:
            continue
        key, value = line.split(':', 1)
        key, value = key.strip(), value.strip()
        if key and value and key not in fields:
            fields[key] = value
    return fields


def _bounded_text(value, pattern):
    if not isinstance(value, str):
        return None
    value = value.strip()
    return value if pattern.fullmatch(value) else None


def _hostname(name=None, root=None):
    # Docker keeps its own UTS hostname unless the host file is mounted in.
    if name is None and root is not None:
        name = _text(Path(root) / 'run/host/hostname')
    if name is None:
        try:
            name = socket.gethostname()
        except OSError:
            return None
    if not isinstance(name, str):
        return None
    return _bounded_text(name.split('.', 1)[0], HOSTNAME)


def _device_tree(root, name):
    return _text(root / 'proc/device-tree' / name) or _text(root / 'sys/firmware/devicetree/base' / name)


def _model(root, cpuinfo):
    model = _device_tree(root, 'model') or cpuinfo.get('Model') or cpuinfo.get('Hardware')
    return _bounded_text(model, MODEL)


def _serial(root, cpuinfo):
    serial = _device_tree(root, 'serial-number') or cpuinfo.get('Serial')
    if not isinstance(serial, str):
        return None
    serial = serial.strip().lower()
    if SERIAL.fullmatch(serial):
        return serial
    if serial and all(c in '0123456789abcdef' for c in serial) and len(serial) < 8:
        serial = serial.zfill(8)
        return serial if SERIAL.fullmatch(serial) else None
    return None


def _cpu_count():
    count = os.cpu_count()
    return count if type(count) is int and 1 <= count <= 16 else None


def _cpu_temp(root):
    raw = _text(root / 'sys/class/thermal/thermal_zone0/temp')
    if raw is None or not raw.lstrip('-').isdigit():
        return None
    celsius = round(int(raw) / 1000.0, 1)
    return celsius if -20.0 <= celsius <= 120.0 else None


def _memory_percent(root):
    text = _text(root / 'proc/meminfo')
    if not text:
        return None
    values = {}
    for line in text.splitlines():
        parts = line.split()
        if len(parts) >= 2 and parts[0] in ('MemTotal:', 'MemAvailable:') and parts[1].isdigit():
            values[parts[0]] = int(parts[1])
    total, available = values.get('MemTotal:'), values.get('MemAvailable:')
    if not total or available is None or available > total:
        return None
    return round(100.0 * (total - available) / total, 1)


def _uptime_seconds(root):
    text = _text(root / 'proc/uptime')
    if not text:
        return None
    try:
        seconds = int(float(text.split()[0]))
    except (ValueError, IndexError):
        return None
    return seconds if 0 <= seconds <= 315_360_000 else None


def _cpu_times(root):
    text = _text(root / 'proc/stat')
    if not text:
        return None
    parts = text.splitlines()[0].split()
    if not parts or parts[0] != 'cpu' or len(parts) < 5:
        return None
    try:
        ticks = [int(item) for item in parts[1:8]]
    except ValueError:
        return None
    idle = ticks[3] + (ticks[4] if len(ticks) > 4 else 0)
    total = sum(ticks)
    return (idle, total) if total > 0 else None


class HostMetrics:
    """Latest host sample. CPU percent needs two /proc/stat reads, so the first tick reports null."""

    def __init__(self, root='/', hostname=None):
        self.root = Path(root)
        self.hostname = hostname
        self._cpu = None

    def sample(self, now=None):
        cpuinfo = _cpuinfo_fields(_text(self.root / 'proc/cpuinfo'))
        return dict(
            ageMs=0,
            hostname=_hostname(self.hostname, self.root),
            model=_model(self.root, cpuinfo),
            serial=_serial(self.root, cpuinfo),
            cpuCount=_cpu_count(),
            cpuPercent=self._cpu_percent(),
            cpuTempC=_cpu_temp(self.root),
            memoryPercent=_memory_percent(self.root),
            uptimeSeconds=_uptime_seconds(self.root),
        )

    def _cpu_percent(self):
        current = _cpu_times(self.root)
        previous, self._cpu = self._cpu, current
        if current is None or previous is None:
            return None
        idle_delta = current[0] - previous[0]
        total_delta = current[1] - previous[1]
        if total_delta <= 0 or idle_delta < 0 or idle_delta > total_delta:
            return None
        percent = round(100.0 * (1.0 - idle_delta / total_delta), 1)
        return percent if 0.0 <= percent <= 100.0 else None


class FakeHostMetrics:
    """Test double: returns a fixed sample and never touches the host."""

    def __init__(self, sample):
        self._sample = dict(sample)

    def sample(self, now=None):
        return dict(self._sample)
