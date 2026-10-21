"""Pure policy for HSMIBot one-key-at-a-time manual mapping.

No ROS or hardware imports. Commands last at most a short deadman pulse.
This is a process-level stop, NOT a substitute for cutting motor power.
"""

from dataclasses import dataclass
import math

LINEAR_MPS = 0.07
LATERAL_MPS = 0.06
ANGULAR_RADPS = 0.20
PULSE_SEC = 0.18
MAX_WHEEL_RPS = 0.80

KEY_TO_TWIST = {
    'w': (LINEAR_MPS, 0.0, 0.0),
    's': (-LINEAR_MPS, 0.0, 0.0),
    'q': (0.0, LATERAL_MPS, 0.0),
    'e': (0.0, -LATERAL_MPS, 0.0),
    'a': (0.0, 0.0, ANGULAR_RADPS),
    'd': (0.0, 0.0, -ANGULAR_RADPS),
}
ZERO = (0.0, 0.0, 0.0)


@dataclass
class PulseGuard:
    last_key_at: float = float('-inf')
    target: tuple = ZERO

    def key(self, key: str, now: float) -> tuple:
        if not math.isfinite(now):
            raise ValueError('Invalid monotonic timestamp')
        # Unknown key, space or escape stops. Invalid keys never preserve speed.
        self.target = KEY_TO_TWIST.get(key.lower(), ZERO) if len(key) == 1 else ZERO
        self.last_key_at = now
        return self.target

    def current(self, now: float) -> tuple:
        if not math.isfinite(now) or now < self.last_key_at or now - self.last_key_at >= PULSE_SEC:
            self.target = ZERO
        return self.target


def validated_wheel_commands(motors) -> list:
    """Validate SDK-bound motor ids and speeds; refuse ambiguous configurations."""
    data = getattr(motors, 'data', None)
    if data is None or len(data) != 4:
        raise ValueError('Expected four motor commands')
    commands = []
    for m in data:
        motor_id, rps = m.id, m.rps
        if isinstance(motor_id, bool) or not isinstance(motor_id, int) or motor_id not in (1, 2, 3, 4):
            raise ValueError('Motor id invalid')
        if not math.isfinite(rps) or abs(rps) > MAX_WHEEL_RPS:
            raise ValueError('Wheel speed outside mapping limit')
        commands.append([motor_id, float(rps)])
    if sorted(x[0] for x in commands) != [1, 2, 3, 4]:
        raise ValueError('Motor ids must be unique')
    return commands
