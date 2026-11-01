import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from hsmibot_gazebo.occupancy_world import (
    OFFICIAL_YAML, parse_pgm, parse_yaml, wall_pose, world_sdf,
)


class OccupancyWorldTests(unittest.TestCase):
    @property
    def maps(self):
        return Path(__file__).resolve().parents[3] / 'slam' / 'maps'

    def test_official_map_origin_and_resolution(self):
        spec = parse_yaml((self.maps / OFFICIAL_YAML).read_text())
        self.assertEqual(spec['image'], 'map_classroom_3_20261023.pgm')
        self.assertEqual(spec['resolution'], 0.05)
        self.assertEqual((spec['origin_x'], spec['origin_y']), (-1.27, -1.32))

    def test_pixel_zero_is_world_origin_cell(self):
        spec = parse_yaml((self.maps / OFFICIAL_YAML).read_text())
        width, height, pixels = parse_pgm(self.maps / spec['image'])
        self.assertEqual((width, height), (109, 76))
        col = int((0 - spec['origin_x']) / spec['resolution'])
        row_from_bottom = int((0 - spec['origin_y']) / spec['resolution'])
        row = height - 1 - row_from_bottom
        self.assertEqual(pixels[row * width + col], 254)

    def test_wall_pose_uses_map_origin(self):
        x, y, size_x, size_y = wall_pose(0, 0, 2, 76, 0.05, -1.27, -1.32)
        self.assertAlmostEqual(size_x, 0.10)
        self.assertAlmostEqual(size_y, 0.05)
        self.assertAlmostEqual(x, -1.27 + 0.05)
        self.assertAlmostEqual(y, -1.32 + (76 - 1 + 0.5) * 0.05)

    def test_generated_world_is_not_the_pgm(self):
        sdf = world_sdf(self.maps / OFFICIAL_YAML)
        self.assertIn('hsmibot_classroom', sdf)
        self.assertIn('ignition::gazebo::systems::Physics', sdf)
        self.assertNotIn('.pgm', sdf)
        self.assertIn('occ_wall_0', sdf)


if __name__ == '__main__':
    unittest.main()
