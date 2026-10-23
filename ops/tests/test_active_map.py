"""Offline checks: no Docker/ROS/hardware, no edits to legacy maps."""
import json
from pathlib import Path
import tempfile
import unittest
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot_ops import active_map


class ActiveMapTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        (self.root / active_map.MAPS_REL).mkdir(parents=True)
        conf = self.root / active_map.CONFIG_REL
        conf.parent.mkdir(parents=True)
        conf.write_text('{"schema_version":"1.0","active_map":null}')
        self.image = self.root / active_map.MAPS_REL / 'site_final.pgm'
        self.image.write_bytes(b'P5\n2 2\n255\n\x00\x00\xff\xff')
        self.yaml = self.root / active_map.MAPS_REL / 'site_final.yaml'
        self.yaml.write_text('image: site_final.pgm\nresolution: 0.05\norigin: [0.0, 0.0, 0.0]\n'
                             'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\nmode: trinary\n')

    def test_unconfigured_never_defaults_to_legacy_map(self):
        status = active_map.inspect(self.root)
        self.assertEqual(status['code'], 'ACTIVE_MAP_NOT_REGISTERED')
        self.assertIsNone(status['docker_map_path'])

    def test_register_one_map_and_verify_hashes(self):
        report = active_map.register('site_final.yaml', self.root)
        self.assertEqual(report['status'], 'REGISTERED')
        self.assertEqual(report['docker_map_path'], '/home/ubuntu/ros2_ws/src/slam/maps/site_final.yaml')
        saved = json.loads((self.root / active_map.CONFIG_REL).read_text())
        self.assertEqual(saved['active_map']['image_name'], 'site_final.pgm')
        self.assertEqual(len(saved['active_map']['image_sha256']), 64)

    def test_changed_image_fails_closed(self):
        active_map.register('site_final.yaml', self.root)
        self.image.write_bytes(b'other')
        self.assertEqual(active_map.inspect(self.root)['code'], 'ACTIVE_MAP_CHANGED')

    def test_changed_yaml_fails_closed(self):
        active_map.register('site_final.yaml', self.root)
        self.yaml.write_text(self.yaml.read_text() + '# edited\n')
        self.assertEqual(active_map.inspect(self.root)['code'], 'ACTIVE_MAP_CHANGED')

    def test_missing_map_image_prevents_registration(self):
        self.image.unlink()
        with self.assertRaisesRegex(active_map.MapPolicyError, 'MAP_IMAGE_MISSING'):
            active_map.register('site_final.yaml', self.root)

    def test_reject_legacy_fallback_and_path_escape(self):
        for name in ('../old.yaml', '/tmp/map.yaml', 'other.txt', 'a/b.yaml'):
            with self.subTest(name=name):
                with self.assertRaises(active_map.MapPolicyError):
                    active_map.register(name, self.root)
        self.assertEqual(active_map.inspect(self.root)['code'], 'ACTIVE_MAP_NOT_REGISTERED')

    def test_re_registration_explicit_only(self):
        active_map.register('site_final.yaml', self.root)
        with self.assertRaisesRegex(active_map.MapPolicyError, 'MAP_ALREADY_REGISTERED'):
            active_map.register('site_final.yaml', self.root)
        self.assertEqual(active_map.register('site_final.yaml', self.root, replace=True)['status'], 'REGISTERED')

    def test_do_not_change_existing_map_files(self):
        before_yaml, before_image = self.yaml.read_bytes(), self.image.read_bytes()
        active_map.register('site_final.yaml', self.root)
        self.assertEqual(self.yaml.read_bytes(), before_yaml)
        self.assertEqual(self.image.read_bytes(), before_image)

    def test_symlink_image_rejected(self):
        self.image.unlink()
        external = self.root / 'outside.pgm'
        external.write_bytes(b'xx')
        self.image.symlink_to(external)
        with self.assertRaisesRegex(active_map.MapPolicyError, 'MAP_IMAGE_MISSING'):
            active_map.register('site_final.yaml', self.root)

    def test_invalid_origin_rejected(self):
        self.yaml.write_text(self.yaml.read_text().replace('[0.0, 0.0, 0.0]', '[0.0, nope, 0.0]'))
        with self.assertRaisesRegex(active_map.MapPolicyError, 'MAP_ORIGIN_INVALID'):
            active_map.register('site_final.yaml', self.root)

if __name__ == '__main__':
    unittest.main()
