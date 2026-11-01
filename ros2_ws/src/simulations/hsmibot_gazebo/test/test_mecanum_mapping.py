import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'driver/controller'))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from hsmibot_gazebo.mecanum_kinematics import ChassisGeometry, JOINTS, joint_velocities_rps
from hsmibot_gazebo.sim_rrc import motor_commands


class Motors:
    def __init__(self, items):
        self.data = items


class Item:
    def __init__(self, motor_id, rps):
        self.id = motor_id
        self.rps = rps


class MecanumMappingTests(unittest.TestCase):
    def test_forward_spins_left_negative_right_positive_rps(self):
        speeds = joint_velocities_rps(0.1, 0.0, 0.0)
        self.assertEqual(set(speeds), set(JOINTS))
        self.assertLess(speeds['wheel_lf_Joint'], 0)
        self.assertLess(speeds['wheel_lb_Joint'], 0)
        self.assertGreater(speeds['wheel_rf_Joint'], 0)
        self.assertGreater(speeds['wheel_rb_Joint'], 0)

    def test_left_strafe_matches_real_chassis_signs(self):
        speeds = joint_velocities_rps(0.0, 0.1, 0.0)
        self.assertGreater(speeds['wheel_lf_Joint'], 0)
        self.assertLess(speeds['wheel_lb_Joint'], 0)
        self.assertGreater(speeds['wheel_rf_Joint'], 0)
        self.assertLess(speeds['wheel_rb_Joint'], 0)

    def test_rotate_matches_real_left_wheel_inversion(self):
        speeds = joint_velocities_rps(0.0, 0.0, 0.4)
        self.assertTrue(all(value > 0 for value in speeds.values()))

    def test_rps_matches_80mm_circumference(self):
        geometry = ChassisGeometry()
        speeds = joint_velocities_rps(0.08, 0.0, 0.0, geometry)
        expected = 0.08 / (math.pi * geometry.wheel_diameter)
        self.assertAlmostEqual(abs(speeds['wheel_lf_Joint']), expected, places=6)

    def test_sim_rrc_maps_motor_ids_onto_joint_order(self):
        commands = motor_commands(Motors([Item(1, 1.0), Item(2, 2.0), Item(3, 3.0), Item(4, 4.0)]))
        self.assertAlmostEqual(commands['wheel_lf_Joint'], 2 * math.pi)
        self.assertAlmostEqual(commands['wheel_lb_Joint'], 4 * math.pi)
        self.assertAlmostEqual(commands['wheel_rf_Joint'], 6 * math.pi)
        self.assertAlmostEqual(commands['wheel_rb_Joint'], 8 * math.pi)


if __name__ == '__main__':
    unittest.main()
