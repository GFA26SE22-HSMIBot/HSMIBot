"""Offline tests for isolated mapping teleop; no ROS, serial or hardware needed."""
import sys
import subprocess
import unittest
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'ros2_ws/src/driver/controller'))
from controller.mapping_guard import (
    PulseGuard, ZERO, PULSE_SEC, KEY_TO_TWIST,
    MAX_WHEEL_RPS, validated_wheel_commands,
)


class MappingGuardTest(unittest.TestCase):
    def test_all_six_directions(self):
        self.assertEqual(len(KEY_TO_TWIST), 6)
        for key in KEY_TO_TWIST:
            self.assertNotEqual(PulseGuard().key(key, 1), ZERO)

    def test_pulse_expires(self):
        guard = PulseGuard()
        self.assertNotEqual(guard.key('w', 3), ZERO)
        self.assertNotEqual(guard.current(3 + PULSE_SEC / 2), ZERO)
        self.assertEqual(guard.current(3 + PULSE_SEC), ZERO)

    def test_non_motion_key_immediately_stops(self):
        for key in (' ', '?', '\x1b'):
            guard = PulseGuard()
            guard.key('w', 1)
            self.assertEqual(guard.key(key, 1.01), ZERO)

    def test_clock_rollback_refuses_motion(self):
        guard = PulseGuard()
        guard.key('w', 20)
        self.assertEqual(guard.current(19), ZERO)

    def test_wheel_commands_are_bounded(self):
        motors = SimpleNamespace(data=[SimpleNamespace(id=i, rps=0.1) for i in (1, 2, 3, 4)])
        self.assertEqual(len(validated_wheel_commands(motors)), 4)
        motors.data[0].rps = MAX_WHEEL_RPS + 0.01
        with self.assertRaises(ValueError):
            validated_wheel_commands(motors)

    def test_invalid_ids(self):
        motors = SimpleNamespace(data=[SimpleNamespace(id=i, rps=0.1) for i in (1, 1, 3, 4)])
        with self.assertRaises(ValueError):
            validated_wheel_commands(motors)

    def test_script_self_test_without_ros(self):
        script = ROOT / 'ros2_ws/src/driver/controller/scripts/hsmibot_mapping_teleop.py'
        run = subprocess.run([sys.executable, str(script), '--self-test'], capture_output=True, text=True)
        self.assertEqual(run.returncode, 0, run.stderr)
        self.assertIn('NO_HARDWARE_TOUCHED', run.stdout)

    def test_script_refuses_live_without_physical_confirmation(self):
        script = ROOT / 'ros2_ws/src/driver/controller/scripts/hsmibot_mapping_teleop.py'
        run = subprocess.run([sys.executable, str(script), '--live'], capture_output=True, text=True)
        self.assertNotEqual(run.returncode, 0)
        self.assertIn('Refused', run.stderr)

    def test_nonfinite_speed_refused(self):
        motors = SimpleNamespace(data=[SimpleNamespace(id=i, rps=float('nan')) for i in (1, 2, 3, 4)])
        with self.assertRaises(ValueError):
            validated_wheel_commands(motors)


if __name__ == '__main__':
    unittest.main()
