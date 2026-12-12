"""Pure frontier explorer helpers (no ROS / no jsonschema)."""

from array import array
from collections import namedtuple
import math
import unittest

from robot_mqtt_gateway.auto_explore import explore_command, nearest_frontier

Grid = namedtuple('Grid', 'width height resolution origin_x origin_y origin_yaw data')


def grid(width, height, cells, resolution=0.05, origin_x=0.0, origin_y=0.0):
    """cells: row-major bottom-up OccupancyGrid values (-1 unknown, 0 free, 100 occupied)."""
    raw = array('b', cells).tobytes()
    return Grid(width, height, resolution, origin_x, origin_y, 0.0, raw)


class AutoExploreTest(unittest.TestCase):
    def test_nearest_frontier_picks_free_cell_beside_unknown(self):
        # 3x3: free centre, unknown to the right, free elsewhere bottom-up.
        # row0 (bottom): free free free
        # row1: free free unknown
        # row2 (top): free free free
        cells = [0, 0, 0, 0, 0, -1, 0, 0, 0]
        g = grid(3, 3, cells, resolution=1.0)
        target = nearest_frontier(g, 0.5, 0.5)
        self.assertIsNotNone(target)
        # Frontier at col=1,row=1 → world (1.5, 1.5)
        self.assertAlmostEqual(target[0], 1.5)
        self.assertAlmostEqual(target[1], 1.5)

    def test_explore_turns_toward_frontier_then_drives(self):
        cells = [0, 0, 0, 0, 0, -1, 0, 0, 0]
        g = grid(3, 3, cells, resolution=1.0)
        # Behind the robot (|bearing| > 90°) → rotate in place, no forward crawl.
        linear, angular = explore_command(g, (0.5, 0.5, math.pi), turn_only=0.1)
        self.assertEqual(linear, 0.0)
        self.assertNotEqual(angular, 0.0)
        # Off-axis but still in the front half-plane → arc (crawl + turn).
        linear, angular = explore_command(g, (0.5, 0.5, 0.0), turn_only=0.1)
        self.assertGreater(linear, 0.0)
        self.assertNotEqual(angular, 0.0)
        # Roughly aimed → full creep forward while turning.
        linear, angular = explore_command(g, (0.5, 0.5, 0.6), turn_only=0.8)
        self.assertGreater(linear, 0.0)
        self.assertNotEqual(angular, 0.0)

    def test_no_frontier_stops(self):
        cells = [0] * 9
        g = grid(3, 3, cells, resolution=1.0)
        self.assertEqual(explore_command(g, (0.5, 0.5, 0.0)), (0.0, 0.0))

    def test_missing_pose_spins(self):
        cells = [0, -1, 0, 0, 0, 0, 0, 0, 0]
        g = grid(3, 3, cells, resolution=1.0)
        linear, angular = explore_command(g, None)
        self.assertEqual(linear, 0.0)
        self.assertGreater(angular, 0.0)

    def test_large_yaw_error_rotates_in_place(self):
        cells = [0, 0, 0, 0, 0, -1, 0, 0, 0]
        g = grid(3, 3, cells, resolution=1.0)
        # Face -x while target is roughly +x/+y.
        linear, angular = explore_command(g, (0.5, 0.5, math.pi), turn_only=0.4)
        self.assertEqual(linear, 0.0)
        self.assertNotEqual(angular, 0.0)

    def test_front_obstacle_forces_turn_not_forward(self):
        cells = [0, 0, 0, 0, 0, -1, 0, 0, 0]
        g = grid(3, 3, cells, resolution=1.0)
        # Aimed well enough that the clear path would drive forward.
        linear, angular = explore_command(g, (0.5, 0.5, 0.6), turn_only=0.8, front_range=0.25)
        self.assertEqual(linear, 0.0)
        self.assertNotEqual(angular, 0.0)
        # Clear front → drive again.
        linear, angular = explore_command(g, (0.5, 0.5, 0.6), turn_only=0.8, front_range=1.0)
        self.assertGreater(linear, 0.0)


if __name__ == '__main__':
    unittest.main()
