"""AUTO_LOCALIZE scan matcher: synthetic trinary maps and ray-cast scans, no ROS."""

import math
import random
import unittest

import numpy as np

from robot_mqtt_gateway import scan_match

RESOLUTION = 0.05
PARAMS = dict(resolution=RESOLUTION, origin=[-1.0, -2.0, 0.0], negate=0, occupied_thresh=0.65, free_thresh=0.196)


def room(width=80, height=60, features=True):
    """8-bit PGM pixels (row 0 = top) of a walled room; features make it asymmetric."""
    grid = np.full((height, width), 254, dtype=np.uint8)
    grid[0, :] = grid[-1, :] = grid[:, 0] = grid[:, -1] = 0
    if features:
        grid[10:14, 15:40] = 0   # a table near the top wall
        grid[35:58, 60:63] = 0   # a partition from the bottom wall
        grid[40:44, 10:14] = 0   # a pillar
    return (width, height, 255, bytes(grid.ravel()))


def raycast(raster, x, y, yaw, beams=720, seed=0):
    width, height, _maximum, pixels = raster
    grid = np.frombuffer(pixels, dtype=np.uint8).reshape(height, width)[::-1]
    rng = random.Random(seed)
    ranges = []
    for k in range(beams):
        angle = yaw - math.pi + 2 * math.pi * k / beams
        hit, r = math.inf, 0.0
        while r < 8.0:
            r += RESOLUTION / 2
            col = int((x + r * math.cos(angle) - PARAMS['origin'][0]) / RESOLUTION)
            row = int((y + r * math.sin(angle) - PARAMS['origin'][1]) / RESOLUTION)
            if not (0 <= col < width and 0 <= row < height):
                break
            if grid[row, col] < 128:
                hit = r + rng.gauss(0, 0.01)
                break
        ranges.append(hit)
    return ranges


def points(ranges, translation=(0.0, 0.0)):
    return scan_match.scan_points(ranges, -math.pi, 2 * math.pi / len(ranges), 0.05, 12.0,
                                  [[1, 0], [0, 1]], translation)


class ScanMatchTests(unittest.TestCase):
    def test_finds_the_pose_the_scan_was_taken_from(self):
        raster = room()
        field = scan_match.MapField(raster, PARAMS)
        for x, y, yaw in ((0.6, -1.2, 0.3), (2.4, -0.4, -2.5), (1.5, 0.1, 1.7)):
            with self.subTest(x=x, y=y, yaw=yaw):
                rx, ry, ryaw, score, second = scan_match.localize(field, points(raycast(raster, x, y, yaw)))
                self.assertLess(math.hypot(rx - x, ry - y), 0.08)
                self.assertLess(abs(scan_match._wrap(ryaw - yaw)), math.radians(3))
                self.assertGreater(score, scan_match.MIN_SCORE)
                self.assertLess(second, scan_match.MAX_SECOND_RATIO * score)

    def test_laser_mount_offset_is_applied(self):
        raster = room()
        field = scan_match.MapField(raster, PARAMS)
        # The laser sits 0.1 m ahead of the base: the scan is taken there, the answer is the base.
        x, y, yaw = 1.0, -1.0, 0.0
        rx, ry, _ryaw, _s, _s2 = scan_match.localize(field, points(raycast(raster, x + 0.1, y, yaw), (0.1, 0.0)))
        self.assertLess(math.hypot(rx - x, ry - y), 0.08)

    def test_a_symmetric_room_is_refused_not_guessed(self):
        raster = room(features=False)
        field = scan_match.MapField(raster, PARAMS)
        with self.assertRaises(scan_match.Ambiguous):
            scan_match.localize(field, points(raycast(raster, 0.2, -1.0, 0.4)))

    def test_a_scan_from_somewhere_else_or_too_short_is_no_match(self):
        field = scan_match.MapField(room(), PARAMS)
        rng = random.Random(3)
        with self.assertRaises(scan_match.NoMatch):
            scan_match.localize(field, points([rng.uniform(0.3, 6.0) for _ in range(720)]))
        with self.assertRaises(scan_match.NoMatch):
            scan_match.localize(field, points([math.inf] * 700 + [1.0] * 20))

    def test_scan_points_drop_invalid_and_body_returns(self):
        ranges = [math.nan, math.inf, 0.1, 0.19, 1.0, 9.0, 12.5]
        found = scan_match.scan_points(ranges, 0.0, 0.1, 0.05, 12.0, [[1, 0], [0, 1]], (0.0, 0.0))
        self.assertEqual(len(found), 1)
        self.assertAlmostEqual(found[0][0], math.cos(0.4))

    def test_time_budget_is_enforced(self):
        raster = room()
        field = scan_match.MapField(raster, PARAMS)
        ticks = iter(range(0, 1000, 10))
        with self.assertRaisesRegex(TimeoutError, 'AUTO_LOCALIZE_TIMEOUT'):
            scan_match.localize(field, points(raycast(raster, 0.6, -1.2, 0.3)), clock=lambda: next(ticks))

    def test_unsupported_maps_are_refused(self):
        with self.assertRaises(ValueError):
            scan_match.MapField(room(), dict(PARAMS, origin=[0.0, 0.0, 0.1]))
        blank = (10, 10, 255, bytes([254] * 100))
        with self.assertRaises(ValueError):
            scan_match.MapField(blank, PARAMS)


if __name__ == '__main__':
    unittest.main()
