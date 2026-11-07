"""Offline observer metrics only; no ROS import/runtime."""
import math
import unittest
from robot_ops.rf2o_drift import PoseDrift


class DriftTests(unittest.TestCase):
    def test_relative_translation_yaw_and_maximum(self):
        observer = PoseDrift()
        observer.add(1, 'odom', 10, 10, math.radians(179))
        observer.add(2, 'odom', 10.3, 10.4, math.radians(-179))
        observer.add(3, 'odom', 10, 10, math.radians(179))
        report = observer.report()
        self.assertAlmostEqual(report['max_translation_m'], 0.5)
        self.assertAlmostEqual(report['max_abs_yaw_deg'], 2)
        self.assertEqual(report['final_translation_m'], 0)

    def test_silence_and_invalid_or_old_samples_are_not_success(self):
        observer = PoseDrift()
        self.assertFalse(observer.report()['available'])
        observer.add(1, 'odom', 0, 0, 0)
        observer.add(1, 'odom', 1, 0, 0)
        observer.add(0.5, 'odom', 1, 0, 0)
        observer.add(2, 'map', 1, 0, 0)
        observer.add(2, 'odom', float('nan'), 0, 0)
        self.assertEqual(observer.report()['samples'], 1)
        self.assertEqual(observer.report()['rejected'], 4)
