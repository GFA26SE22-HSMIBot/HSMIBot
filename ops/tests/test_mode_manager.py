"""T06 Robot Mode Manager: temporary repository/mode directory, fake script runner and launch probe only.

Never starts ROS, Docker, systemd or the real bringup scripts.
"""

import contextlib
import io
import json
import os
from pathlib import Path
import shutil
import stat
import sys
import tempfile
import unittest
import uuid

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot_ops import active_map, mode_manager
from robot_ops.mode_manager import ModeManager

ROOT = Path(__file__).resolve().parents[2]
OFFICIAL = 'map_apartment_20261104'
FULL = 'python3 /opt/ros/humble/bin/ros2 launch /home/ubuntu/ros2_ws/src/bringup/launch/hsmibot_full.launch.py'
MAPPING = 'python3 /opt/ros/humble/bin/ros2 launch /home/ubuntu/ros2_ws/src/bringup/launch/hsmibot_mapping.launch.py'
STATUS_KEYS = {'mode', 'state', 'activeMap', 'activeMapSha256', 'previousMap', 'maps', 'lastRequestId', 'lastResult',
               'driveMode', 'updatedAt'}
# Fixture hash of the official apartment PGM (host active-map.json may pin another map).
OFFICIAL_SHA = active_map.sha256_file(ROOT / active_map.MAPS_REL / (OFFICIAL + '.pgm'))


class SyncJob:
    """Runs the restart commands inline (the real Job uses a thread)."""

    def __init__(self, runner, commands):
        self.codes = [runner(argv) for argv in commands]

    def alive(self):
        return False

    @property
    def failed(self):
        return any(self.codes)


def trinary_pgm(width, height, values=None):
    values = values if values is not None else bytes([254] * (width * height))
    return b'P5\n%d %d\n255\n' % (width, height) + bytes(values)


def saved_yaml(name, **changes):
    fields = dict(image=name + '.pgm', mode='trinary', resolution=0.05, origin='[-1.0, -2.0, 0.0]',
                  negate=0, occupied_thresh=0.65, free_thresh=0.25)
    fields.update(changes)
    return ''.join('%s: %s\n' % item for item in fields.items() if item[1] is not None).encode()


class ModeManagerCase(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        base = Path(self.directory.name).resolve()
        self.repo, self.mode_dir = base / 'repo', base / 'mode'
        self.maps = self.repo / active_map.MAPS_REL
        self.config = (self.repo / active_map.CONFIG_REL).parent
        self.maps.mkdir(parents=True)
        self.config.mkdir(parents=True)
        for suffix in ('.yaml', '.pgm'):
            shutil.copyfile(ROOT / active_map.MAPS_REL / (OFFICIAL + suffix), self.maps / (OFFICIAL + suffix))
        # Host registry may pin another map; the suite fixtures assert the official apartment map.
        record = active_map.fingerprint(self.repo, OFFICIAL + '.yaml')
        (self.repo / active_map.CONFIG_REL).write_text(json.dumps(
            dict(schema_version='1.0', active_map=record), separators=(',', ':')))
        agent = self.repo / 'ros2_ws/src/robot_agent/robot_agent'
        agent.mkdir(parents=True)
        shutil.copyfile(ROOT / 'ros2_ws/src/robot_agent/robot_agent/start_pose.py', agent / 'start_pose.py')
        for name in ('requests', 'pending-maps'):
            (self.mode_dir / name).mkdir(parents=True)
        self.wall, self.mono = 1800000000.0, 100.0
        self.calls, self.codes = [], {}
        self.launch = (7, FULL)
        self.manager = self.make()
        self.start_module = self.manager.start_pose

    def make(self, **kwargs):
        def runner(argv):
            self.calls.append([str(part) for part in argv])
            return self.codes.get(Path(str(argv[0])).name, 0)
        return ModeManager(self.mode_dir, self.repo, runner=runner, probe=lambda: self.launch,
                           clock=lambda: self.wall, monotonic=lambda: self.mono, job=SyncJob,
                           log=lambda message: None, **kwargs)

    def request(self, operation, params=None, created=None, request_id=None, **overrides):
        request_id = request_id or str(uuid.uuid4())
        value = dict(schema_version=1, request_id=request_id, operation=operation, params=params or {},
                     created_at=self.wall if created is None else created)
        value.update(overrides)
        (self.mode_dir / 'requests' / (request_id + '.json')).write_text(json.dumps(value))
        return request_id

    def status(self):
        raw = (self.mode_dir / 'status.json').read_bytes()
        value = json.loads(raw)
        self.assertEqual(set(value), STATUS_KEYS)
        return value

    def activate(self):
        """Startup: observe the current launch so requests are served."""
        self.manager.tick()
        self.assertEqual(self.manager.state, 'ACTIVE')

    def pending(self, name, yaml_raw=None, pgm_raw=None):
        (self.mode_dir / 'pending-maps' / (name + '.yaml')).write_bytes(yaml_raw or saved_yaml(name))
        (self.mode_dir / 'pending-maps' / (name + '.pgm')).write_bytes(pgm_raw or trinary_pgm(4, 3))

    def free_cell(self):
        import yaml
        params = yaml.safe_load((self.maps / (OFFICIAL + '.yaml')).read_text())
        width, height, maximum, pixels = self.start_module.pgm(self.maps / params['image'])
        found = {}
        for row in range(height):
            for col in range(width):
                occupancy = 1.0 - pixels[row * width + col] / maximum
                kind = 'free' if occupancy < params['free_thresh'] else 'blocked'
                found.setdefault(kind, (params['origin'][0] + (col + 0.5) * params['resolution'],
                                        params['origin'][1] + (height - 1 - row + 0.5) * params['resolution']))
        return found['free'], found['blocked']

    def write_start(self, map_stem=OFFICIAL):
        (x, y), _ = self.free_cell()
        record = dict(schema_version='1.0', map_name=map_stem + '.yaml', endpoint_key='START', x=x, y=y, yaw=0.0)
        (self.config / 'start-pose.json').write_text(json.dumps(record))
        return (self.config / 'start-pose.json').read_bytes()

    def configured(self):
        return self.start_module.configured_start(self.config.parent, self.maps)[0]

    def sha(self, stem):
        return active_map.sha256_file(self.maps / (stem + '.pgm'))

    def apply(self, stem, sha=None, **kwargs):
        return self.request('APPLY_MAP', {'name': stem, 'imageSha256': sha or self.sha(stem)}, **kwargs)


class StartupAndStatusTests(ModeManagerCase):
    def test_no_mode_file_is_navigation_and_status_is_written_atomically(self):
        self.assertEqual(self.manager.mode, 'NAVIGATION')
        self.assertEqual(self.manager.state, 'SWITCHING')
        self.manager.tick()
        value = self.status()
        self.assertEqual(value, dict(mode='NAVIGATION', state='ACTIVE', activeMap=OFFICIAL, activeMapSha256=OFFICIAL_SHA,
                                     previousMap=None, maps=[OFFICIAL], lastRequestId=None, lastResult=None,
                                     driveMode=None, updatedAt=self.wall))
        path = self.mode_dir / 'status.json'
        self.assertEqual(stat.S_IMODE(path.stat().st_mode), 0o644)
        self.assertEqual(sorted(p.name for p in self.mode_dir.iterdir()), ['pending-maps', 'requests', 'status.json'])
        self.assertFalse((self.mode_dir / 'mode').exists(), 'startup never writes the mode file')
        self.assertEqual(self.calls, [], 'startup never restarts anything')

    def test_mapping_mode_file_is_honoured_and_only_the_matching_launch_counts(self):
        (self.mode_dir / 'mode').write_text('MAPPING\n')
        manager = self.make()
        self.assertEqual(manager.mode, 'MAPPING')
        manager.tick()
        self.assertEqual(manager.state, 'SWITCHING')  # FULL launch observed, MAPPING expected
        self.launch = (8, MAPPING)
        manager.tick()
        self.assertEqual(manager.state, 'ACTIVE')
        for content in ('mapping', 'MAPPING X', 'NAVIGATION'):
            (self.mode_dir / 'mode').write_text(content)
            self.assertEqual(mode_manager.read_mode(self.mode_dir / 'mode'), 'NAVIGATION')

    def test_unobserved_launch_fails_after_the_timeout_and_recovers_when_seen(self):
        self.launch = None
        self.manager.tick()
        self.mono += mode_manager.SWITCH_TIMEOUT_SECONDS
        self.manager.tick()
        self.assertEqual(self.status()['state'], 'FAILED')
        self.assertIsNone(self.status()['lastResult'], 'no request: no result is invented')
        self.launch = (9, FULL)
        self.mono += mode_manager.FAILED_PROBE_SECONDS
        self.manager.tick()
        self.assertEqual(self.status()['state'], 'ACTIVE')

    def test_heartbeat_refreshes_updated_at(self):
        self.activate()
        self.wall += 2
        self.mono += 2
        self.manager.tick()
        self.assertEqual(self.status()['updatedAt'], self.wall - 2)
        self.wall += 1.5
        self.mono += 1.5
        self.manager.tick()
        self.assertEqual(self.status()['updatedAt'], self.wall)

    def test_status_cli_prints_without_writing(self):
        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            self.assertEqual(mode_manager.main(['--mode-dir', str(self.mode_dir), '--repo', str(self.repo), 'status']), 0)
        self.assertEqual(set(json.loads(output.getvalue())), STATUS_KEYS)
        self.assertFalse((self.mode_dir / 'status.json').exists())


class RequestValidationTests(ModeManagerCase):
    def setUp(self):
        super().setUp()
        self.activate()

    def assert_rejected(self, code, request_id=None):
        value = self.status()
        self.assertEqual((value['lastRequestId'], value['lastResult']), (request_id, code))
        self.assertEqual(list((self.mode_dir / 'requests').iterdir()), [], 'processed requests are deleted')
        self.assertEqual(self.calls, [])
        self.assertFalse((self.mode_dir / 'mode').exists())

    def test_expired_and_future_requests_are_never_executed(self):
        for created in (self.wall - 60.001, self.wall + 5.5):
            request_id = self.request('START_MAPPING', created=created)
            self.manager.tick()
            self.assert_rejected('REQUEST_EXPIRED', request_id)
        request_id = self.request('START_MAPPING', created=self.wall - 59.9)
        self.manager.tick()
        self.assertEqual(self.status()['lastRequestId'], request_id)
        self.assertEqual(self.manager.mode, 'MAPPING')

    def test_restart_gateway_restarts_only_the_gateway_container(self):
        self.activate()
        request_id = self.request('RESTART_GATEWAY')
        self.manager.tick()
        self.assertEqual(self.status()['lastResult'], 'GATEWAY_RESTART_REQUESTED')
        self.assertEqual(self.status()['lastRequestId'], request_id)
        self.assertEqual(self.manager.mode, 'NAVIGATION')
        self.assertEqual(self.launch, (7, FULL))
        restarted = [call for call in self.calls if call[-1:] == ['restart-gateway']]
        self.assertEqual(len(restarted), 1)
        self.assertTrue(restarted[0][0].endswith('hsmibot-containers.sh'))
        self.assertFalse(any('hsmibot-stop-launch.sh' in part for call in self.calls for part in call))

    def test_malformed_unknown_and_path_like_requests_are_rejected(self):
        cases = [dict(operation='REBOOT'), dict(operation='SHELL', params={'cmd': 'rm -rf /'}),
                 dict(operation='SAVE_MAP', params={'name': '../../etc/passwd'}),
                 dict(operation='SAVE_MAP', params={'name': 'Home'}), dict(operation='SAVE_MAP', params={'name': 'ab'}),
                 dict(operation='APPLY_MAP', params={'name': 'home/../x', 'imageSha256': '0' * 64}),
                 dict(operation='APPLY_MAP', params={}), dict(operation='APPLY_MAP', params={'name': 'home_1'}),
                 dict(operation='APPLY_MAP', params={'name': 'home_1', 'imageSha256': 'A' * 64}),
                 dict(operation='APPLY_MAP', params={'name': 'home_1', 'imageSha256': '0' * 63}),
                 dict(operation='APPLY_MAP', params={'name': 'home_1', 'imageSha256': '0' * 64, 'path': '/tmp/x'}),
                 dict(operation='START_MAPPING', params={'force': True}),
                 dict(operation='SAVE_START', params={'x': True, 'y': 0, 'yaw': 0}),
                 dict(operation='SAVE_START', params={'x': 0, 'y': 0, 'yaw': 4}),
                 dict(operation='START_MAPPING', schema_version=True), dict(operation='START_MAPPING', schema_version=2),
                 dict(operation='START_MAPPING', created_at='now'), dict(operation='START_MAPPING', extra=1)]
        for case in cases:
            case = dict(case)
            operation, params = case.pop('operation'), case.pop('params', None)
            request_id = self.request(operation, params, **case)
            with self.subTest(case=case, operation=operation, params=params):
                self.manager.tick()
                self.assert_rejected('REQUEST_INVALID', request_id)

    def test_file_name_must_be_the_request_id_and_symlinks_are_not_followed(self):
        requests = self.mode_dir / 'requests'
        request_id = str(uuid.uuid4())
        value = dict(schema_version=1, request_id=request_id, operation='START_MAPPING', params={}, created_at=self.wall)
        (requests / (str(uuid.uuid4()) + '.json')).write_text(json.dumps(value))
        self.manager.tick()
        self.assertEqual(self.status()['lastResult'], 'REQUEST_INVALID')
        target = Path(self.directory.name) / 'outside.json'
        target.write_text(json.dumps(value))
        (requests / (request_id + '.json')).symlink_to(target)
        self.manager.tick()
        self.assert_rejected('REQUEST_INVALID', request_id)
        self.assertTrue(target.exists(), 'a symlink target is never touched')
        (requests / (request_id + '.json')).write_text('{"schema_version":1,"schema_version":1}')
        self.manager.tick()
        self.assert_rejected('REQUEST_INVALID', request_id)
        (requests / (request_id + '.json')).write_bytes(b' ' * (mode_manager.MAX_REQUEST_BYTES + 1))
        self.manager.tick()
        self.assert_rejected('REQUEST_INVALID', request_id)
        (requests / '.partial.json.tmp').write_text('{}')
        self.manager.tick()
        self.assertTrue((requests / '.partial.json.tmp').exists(), 'the Gateway temp file is not consumed')

    def test_one_request_at_a_time_oldest_first(self):
        first = self.request('START_MAPPING', created=self.wall - 2)
        second = self.apply(OFFICIAL, created=self.wall - 1)
        self.manager.tick()
        self.assertEqual((self.status()['lastRequestId'], self.manager.state), (first, 'SWITCHING'))
        self.manager.tick()  # the launch is not new yet: nothing else is processed while switching
        self.assertTrue((self.mode_dir / 'requests' / (second + '.json')).exists())
        self.launch = (8, MAPPING)
        self.manager.tick()
        value = self.status()
        # The active map from MAPPING: back to NAVIGATION on the same registry, START untouched.
        self.assertEqual((value['lastRequestId'], value['lastResult'], value['mode']), (second, None, 'NAVIGATION'))
        self.launch = (9, FULL)
        self.manager.tick()
        self.assertEqual((self.status()['lastRequestId'], self.status()['lastResult']), (second, 'MAP_APPLIED'))


class ModeSwitchTests(ModeManagerCase):
    def setUp(self):
        super().setUp()
        self.activate()

    def test_start_and_stop_mapping_restart_only_through_the_stop_script(self):
        request_id = self.request('START_MAPPING')
        self.manager.tick()
        self.assertEqual((self.mode_dir / 'mode').read_text(), 'MAPPING\n')
        self.assertEqual(stat.S_IMODE((self.mode_dir / 'mode').stat().st_mode), 0o644)
        self.assertEqual(self.calls, [[str(self.repo / 'ops/bringup/hsmibot-stop-launch.sh')]])
        value = self.status()
        self.assertEqual((value['mode'], value['state'], value['lastRequestId'], value['lastResult']),
                         ('MAPPING', 'SWITCHING', request_id, None))
        self.assertEqual(value['driveMode'], 'MANUAL')
        self.manager.tick()  # the old launch (same PID) is still the one running
        self.assertEqual(self.manager.state, 'SWITCHING')
        self.launch = (11, MAPPING)
        self.manager.tick()
        value = self.status()
        self.assertEqual((value['state'], value['lastResult']), ('ACTIVE', 'MODE_ACTIVE'))
        stop_id = self.request('STOP_MAPPING')
        self.manager.tick()
        self.assertEqual((self.mode_dir / 'mode').read_text(), 'NAVIGATION\n')
        self.launch = (12, FULL)
        self.manager.tick()
        value = self.status()
        self.assertEqual((value['mode'], value['state'], value['lastRequestId'], value['lastResult']),
                         ('NAVIGATION', 'ACTIVE', stop_id, 'MODE_ACTIVE'))
        self.assertIsNone(value['driveMode'])
        self.assertEqual(len(self.calls), 2)

    def test_start_mapping_auto_records_drive_mode(self):
        self.request('START_MAPPING', params={'driveMode': 'AUTO'})
        self.manager.tick()
        self.launch = (21, MAPPING)
        self.manager.tick()
        value = self.status()
        self.assertEqual((value['mode'], value['state'], value['driveMode']), ('MAPPING', 'ACTIVE', 'AUTO'))

    def test_mode_mismatch(self):
        request_id = self.request('STOP_MAPPING')
        self.manager.tick()
        self.assertEqual(self.status()['lastResult'], 'MODE_MISMATCH')
        self.assertEqual(self.calls, [])
        self.request('START_MAPPING')
        self.manager.tick()
        self.launch = (13, MAPPING)
        self.manager.tick()
        request_id = self.request('START_MAPPING')
        self.manager.tick()
        self.assertEqual(self.status()['lastRequestId'], request_id)
        self.assertEqual(self.status()['lastResult'], 'MODE_MISMATCH')

    def test_wrong_launch_or_failed_script_is_switch_failed(self):
        self.request('START_MAPPING')
        self.manager.tick()
        self.launch = (14, FULL)  # restarted, but not in the requested mode
        self.manager.tick()
        self.mono += mode_manager.SWITCH_TIMEOUT_SECONDS
        self.manager.tick()
        self.assertEqual((self.status()['state'], self.status()['lastResult']), ('FAILED', 'SWITCH_FAILED'))
        self.codes['hsmibot-stop-launch.sh'] = 1
        self.request('STOP_MAPPING')
        self.manager.tick()
        self.manager.tick()
        self.assertEqual((self.status()['state'], self.status()['lastResult']), ('FAILED', 'SWITCH_FAILED'))

    def test_only_fixed_repository_scripts_are_ever_run(self):
        self.request('START_MAPPING')
        self.manager.tick()
        self.launch = (15, MAPPING)
        self.manager.tick()
        self.pending('home_one')
        self.request('SAVE_MAP', {'name': 'home_one'})
        self.manager.tick()
        self.apply('home_one')
        self.manager.tick()
        allowed = {(str(self.repo / 'ops/bringup/hsmibot-stop-launch.sh'),),
                   (str(self.repo / 'ops/bringup/hsmibot-containers.sh'), 'restart-gateway')}
        self.assertTrue(self.calls)
        self.assertTrue({tuple(call) for call in self.calls} <= allowed, self.calls)


class SaveMapTests(ModeManagerCase):
    def setUp(self):
        super().setUp()
        self.activate()

    def save(self, name='home_20261110'):
        request_id = self.request('SAVE_MAP', {'name': name})
        self.manager.tick()
        return request_id, self.status()

    def test_valid_pending_map_is_installed_read_only_and_listed(self):
        pgm = trinary_pgm(3, 2, [0, 205, 254, 254, 205, 0])
        self.pending('home_20261110', pgm_raw=pgm)
        yaml_raw = (self.mode_dir / 'pending-maps/home_20261110.yaml').read_bytes()
        request_id, value = self.save()
        self.assertEqual((value['lastRequestId'], value['lastResult']), (request_id, 'MAP_SAVED'))
        self.assertIn('home_20261110', value['maps'])
        for suffix, raw in (('.pgm', pgm), ('.yaml', yaml_raw)):
            path = self.maps / ('home_20261110' + suffix)
            self.assertEqual(path.read_bytes(), raw)
            self.assertEqual(stat.S_IMODE(path.stat().st_mode), 0o444)
        self.assertEqual(list((self.mode_dir / 'pending-maps').iterdir()), [])
        self.assertEqual(active_map.inspect(self.repo)['map_name'], OFFICIAL + '.yaml', 'saving never applies')
        self.assertEqual(self.calls, [])
        self.assertEqual(sorted(p.name for p in self.maps.iterdir() if p.name.startswith('.')), [])

    def test_existing_names_are_never_overwritten(self):
        self.pending('home_20261110')
        self.save()
        before = {p.name: p.read_bytes() for p in self.maps.iterdir()}
        self.pending('home_20261110', pgm_raw=trinary_pgm(2, 2))
        _, value = self.save()
        self.assertEqual(value['lastResult'], 'MAP_EXISTS')
        self.pending(OFFICIAL)
        _, value = self.save(OFFICIAL)
        self.assertEqual(value['lastResult'], 'MAP_EXISTS')
        self.assertEqual({p.name: p.read_bytes() for p in self.maps.iterdir()}, before)
        self.assertEqual(list((self.mode_dir / 'pending-maps').iterdir()), [])

    def test_invalid_pending_maps_are_rejected_without_touching_the_catalog(self):
        name = 'home_bad'
        cases = dict(
            missing=None, pixel=(None, trinary_pgm(2, 1, [254, 100])), too_wide=(None, trinary_pgm(2049, 1)),
            p2=(None, b'P2\n1 1\n255\n254\n'), sixteen_bit=(None, b'P5\n1 1\n65535\n\x00\xfe'),
            truncated=(None, trinary_pgm(2, 2)[:-1]), image=(saved_yaml(name, image='other.pgm'), None),
            scale=(saved_yaml(name, mode='scale'), None), negate=(saved_yaml(name, negate=1), None),
            extra=(saved_yaml(name) + b'extra: 1\n', None), missing_key=(saved_yaml(name, free_thresh=None), None),
            thresholds=(saved_yaml(name, free_thresh=0.7), None), origin=(saved_yaml(name, origin='[0, 0]'), None),
            yaw=(saved_yaml(name, origin='[0, 0, 4]'), None), resolution=(saved_yaml(name, resolution=0), None),
            not_yaml=(b'image: [', None))
        before = sorted(p.name for p in self.maps.iterdir())
        for label, files in cases.items():
            with self.subTest(label):
                if files is not None:
                    self.pending(name, *files)
                _, value = self.save(name)
                self.assertEqual(value['lastResult'], 'MAP_INVALID')
                self.assertEqual(sorted(p.name for p in self.maps.iterdir()), before)
                self.assertEqual(list((self.mode_dir / 'pending-maps').iterdir()), [])

    def test_symlinked_pending_files_are_not_followed(self):
        outside = Path(self.directory.name) / 'outside.pgm'
        outside.write_bytes(trinary_pgm(2, 2))
        (self.mode_dir / 'pending-maps/home_link.yaml').write_bytes(saved_yaml('home_link'))
        (self.mode_dir / 'pending-maps/home_link.pgm').symlink_to(outside)
        _, value = self.save('home_link')
        self.assertEqual(value['lastResult'], 'MAP_INVALID')
        self.assertFalse((self.maps / 'home_link.pgm').exists())
        self.assertTrue(outside.exists())


class ApplyRollbackTests(ModeManagerCase):
    def setUp(self):
        super().setUp()
        self.activate()
        self.pending('home_20261110')
        self.request('SAVE_MAP', {'name': 'home_20261110'})
        self.manager.tick()
        self.registry_before = (self.repo / active_map.CONFIG_REL).read_bytes()

    def finish_switch(self, pid):
        self.launch = (pid, FULL)
        self.manager.tick()
        return self.status()

    def test_apply_backs_up_registry_moves_start_aside_and_restarts_launch_and_gateway(self):
        start = self.write_start()
        self.assertEqual(self.configured(), 'START_POSE_CONFIGURED')
        request_id = self.apply('home_20261110')
        self.manager.tick()
        self.assertEqual((self.config / 'active-map.previous.json').read_bytes(), self.registry_before)
        report = active_map.inspect(self.repo)
        self.assertEqual((report['status'], report['map_name']), ('REGISTERED', 'home_20261110.yaml'))
        self.assertEqual(stat.S_IMODE((self.repo / active_map.CONFIG_REL).stat().st_mode), 0o644)
        self.assertFalse((self.config / 'start-pose.json').exists())
        self.assertEqual((self.config / ('start-pose.json.%s.bak' % OFFICIAL)).read_bytes(), start)
        self.assertEqual(self.configured(), 'START_POSE_UNCONFIGURED')
        self.assertEqual(self.calls, [[str(self.repo / 'ops/bringup/hsmibot-stop-launch.sh')],
                                      [str(self.repo / 'ops/bringup/hsmibot-containers.sh'), 'restart-gateway']])
        value = self.status()
        self.assertEqual((value['state'], value['lastRequestId'], value['lastResult']), ('SWITCHING', request_id, None))
        value = self.finish_switch(21)
        self.assertEqual((value['mode'], value['state'], value['activeMap'], value['previousMap'], value['lastResult']),
                         ('NAVIGATION', 'ACTIVE', 'home_20261110', OFFICIAL, 'MAP_APPLIED'))
        self.assertEqual(value['activeMapSha256'], self.sha('home_20261110'))

    def test_apply_from_mapping_returns_to_navigation(self):
        self.request('START_MAPPING')
        self.manager.tick()
        self.launch = (30, MAPPING)
        self.manager.tick()
        self.apply('home_20261110')
        self.manager.tick()
        self.assertEqual((self.mode_dir / 'mode').read_text(), 'NAVIGATION\n')
        self.assertEqual(self.finish_switch(31)['lastResult'], 'MAP_APPLIED')

    def test_apply_refusals_change_nothing(self):
        start = self.write_start()
        (self.maps / 'home_broken.yaml').write_bytes(saved_yaml('home_broken'))
        for name, sha, code in (('home_missing', '0' * 64, 'MAP_NOT_FOUND'), ('home_broken', '0' * 64, 'MAP_INVALID'),
                                ('home_20261110', '0' * 64, 'MAP_HASH_MISMATCH'),
                                (OFFICIAL, OFFICIAL_SHA, 'MAP_APPLIED')):  # already active: nothing restarts
            with self.subTest(name=name):
                self.apply(name, sha)
                self.manager.tick()
                self.assertEqual(self.status()['lastResult'], code)
                self.assertEqual((self.repo / active_map.CONFIG_REL).read_bytes(), self.registry_before)
                self.assertEqual((self.config / 'start-pose.json').read_bytes(), start)
                self.assertFalse((self.config / 'active-map.previous.json').exists())
                self.assertEqual(self.calls, [])

    def test_rollback_restores_registry_and_that_maps_start(self):
        start = self.write_start()
        self.request('ROLLBACK_MAP')
        self.manager.tick()
        self.assertEqual(self.status()['lastResult'], 'NO_PREVIOUS_MAP')
        self.apply('home_20261110')
        self.manager.tick()
        self.finish_switch(40)
        applied = (self.repo / active_map.CONFIG_REL).read_bytes()
        self.calls.clear()
        request_id = self.request('ROLLBACK_MAP')
        self.manager.tick()
        self.assertEqual((self.repo / active_map.CONFIG_REL).read_bytes(), self.registry_before)
        self.assertEqual((self.config / 'active-map.previous.json').read_bytes(), applied)
        self.assertEqual((self.config / 'start-pose.json').read_bytes(), start)
        self.assertEqual(self.configured(), 'START_POSE_CONFIGURED')
        self.assertEqual(len(self.calls), 2)
        value = self.finish_switch(41)
        self.assertEqual((value['activeMap'], value['previousMap'], value['lastRequestId'], value['lastResult']),
                         (OFFICIAL, 'home_20261110', request_id, 'MAP_ROLLED_BACK'))

    def test_rollback_refuses_a_previous_registry_whose_files_changed(self):
        self.apply('home_20261110')
        self.manager.tick()
        self.finish_switch(50)
        previous = json.loads((self.config / 'active-map.previous.json').read_text())
        previous['active_map']['image_sha256'] = '0' * 64
        (self.config / 'active-map.previous.json').write_text(json.dumps(previous))
        current = (self.repo / active_map.CONFIG_REL).read_bytes()
        self.calls.clear()
        self.request('ROLLBACK_MAP')
        self.manager.tick()
        self.assertEqual(self.status()['lastResult'], 'NO_PREVIOUS_MAP')
        self.assertEqual((self.repo / active_map.CONFIG_REL).read_bytes(), current)
        self.assertEqual(self.calls, [])


class MultiMapTests(ModeManagerCase):
    """docs/contracts/multi-map-v1.md section 4: hash pin, start limit, rollback on failure, once per request."""

    def setUp(self):
        super().setUp()
        self.activate()
        self.pending('home_20261110')
        self.request('SAVE_MAP', {'name': 'home_20261110'})
        self.manager.tick()
        self.registry_before = (self.repo / active_map.CONFIG_REL).read_bytes()
        self.start_before = self.write_start()

    def restarts(self, *ages):
        (self.mode_dir / 'restarts.json').write_text(json.dumps(dict(schema_version=1,
                                                                     starts=[self.wall - age for age in ages])))

    def assert_unchanged(self, mode='NAVIGATION'):
        self.assertEqual((self.repo / active_map.CONFIG_REL).read_bytes(), self.registry_before)
        self.assertEqual((self.config / 'start-pose.json').read_bytes(), self.start_before)
        self.assertFalse((self.config / 'active-map.previous.json').exists())
        self.assertEqual(self.manager.mode, mode)

    def test_status_reports_the_registry_image_hash_of_the_verified_active_map(self):
        self.manager.write_status()
        self.assertEqual(self.status()['activeMapSha256'], OFFICIAL_SHA)
        registry = json.loads(self.registry_before)
        registry['active_map']['image_sha256'] = '0' * 64
        (self.repo / active_map.CONFIG_REL).write_text(json.dumps(registry))
        self.manager.write_status()
        self.assertEqual((self.status()['activeMap'], self.status()['activeMapSha256']), (None, None))

    def test_a_switch_beyond_the_systemd_start_limit_is_refused_before_stopping_anything(self):
        self.restarts(10, 100, 200, 599)
        for operation, params in (('START_MAPPING', {}), ('ROLLBACK_MAP', None)):
            if operation == 'ROLLBACK_MAP':
                shutil.copyfile(self.repo / active_map.CONFIG_REL, self.config / 'active-map.previous.json')
            request_id = self.request(operation, params)
            self.manager.tick()
            value = self.status()
            self.assertEqual((value['lastRequestId'], value['lastResult'], value['mode'], value['state']),
                             (request_id, 'MODE_SWITCH_RATE_LIMITED', 'NAVIGATION', 'ACTIVE'))
            (self.config / 'active-map.previous.json').unlink(missing_ok=True)
        self.apply('home_20261110')
        self.manager.tick()
        self.assertEqual(self.status()['lastResult'], 'MODE_SWITCH_RATE_LIMITED')
        self.assert_unchanged()
        self.assertEqual(self.calls, [])
        self.assertFalse((self.mode_dir / 'mode').exists())

    def test_apply_needs_room_for_its_own_rollback_and_old_restarts_expire(self):
        self.restarts(10, 20, 30)  # a switch fits, an apply (new map + possible rollback relaunch) does not
        self.apply('home_20261110')
        self.manager.tick()
        self.assertEqual(self.status()['lastResult'], 'MODE_SWITCH_RATE_LIMITED')
        self.assert_unchanged()
        self.restarts(10, 20, 600.5, 900)
        self.apply('home_20261110')
        self.manager.tick()
        self.assertEqual(self.manager.state, 'SWITCHING')
        starts = json.loads((self.mode_dir / 'restarts.json').read_text())['starts']
        self.assertEqual(sorted(self.wall - t for t in starts), [0, 10, 20], 'recorded before anything stopped')

    def test_restarts_are_counted_across_manager_restarts(self):
        for index in range(2):
            self.request('START_MAPPING')
            self.manager.tick()
            self.launch = (100 + 2 * index, MAPPING)
            self.manager.tick()
            self.request('STOP_MAPPING')
            self.manager.tick()
            self.launch = (101 + 2 * index, FULL)
            self.manager.tick()
        self.assertEqual(self.status()['lastResult'], 'MODE_ACTIVE')
        self.manager = self.make()
        self.activate_after_restart()
        self.request('START_MAPPING')
        self.manager.tick()
        self.assertEqual(self.status()['lastResult'], 'MODE_SWITCH_RATE_LIMITED')
        self.assertEqual(len(self.calls), 4)
        self.wall += mode_manager.START_LIMIT_INTERVAL_SECONDS
        self.request('START_MAPPING')
        self.manager.tick()
        self.assertEqual(self.manager.mode, 'MAPPING')

    def activate_after_restart(self):
        self.launch = (self.launch[0] + 50, FULL)
        self.manager.tick()
        self.assertEqual(self.manager.state, 'ACTIVE')

    def test_a_relaunch_that_never_comes_back_is_switch_failed_and_never_success(self):
        request_id = self.request('START_MAPPING')
        self.manager.tick()
        for _ in range(3):
            self.mono += mode_manager.SWITCH_TIMEOUT_SECONDS / 3
            self.manager.tick()
        value = self.status()
        self.assertEqual((value['state'], value['lastRequestId'], value['lastResult']),
                         ('FAILED', request_id, 'SWITCH_FAILED'))
        self.launch = (70, MAPPING)  # systemd came back later (e.g. after reset-failed + robot-up)
        self.mono += mode_manager.FAILED_PROBE_SECONDS
        self.manager.tick()
        self.assertEqual((self.status()['state'], self.status()['lastResult']), ('ACTIVE', 'SWITCH_FAILED'))

    def test_apply_whose_relaunch_is_not_observed_restores_registry_and_start_then_relaunches(self):
        request_id = self.apply('home_20261110')
        self.manager.tick()
        self.assertEqual(active_map.inspect(self.repo)['map_name'], 'home_20261110.yaml')
        self.assertFalse((self.config / 'start-pose.json').exists())
        self.mono += mode_manager.SWITCH_TIMEOUT_SECONDS  # the launch with the new map never appeared
        self.manager.tick()
        self.assert_unchanged()
        self.assertEqual(self.configured(), 'START_POSE_CONFIGURED')
        value = self.status()
        self.assertEqual((value['state'], value['activeMap'], value['lastRequestId'], value['lastResult']),
                         ('SWITCHING', OFFICIAL, request_id, None))
        stop = [str(self.repo / 'ops/bringup/hsmibot-stop-launch.sh')]
        gateway = [str(self.repo / 'ops/bringup/hsmibot-containers.sh'), 'restart-gateway']
        self.assertEqual(self.calls, [stop, gateway, stop, gateway])
        self.launch = (80, FULL)
        self.manager.tick()
        value = self.status()
        self.assertEqual((value['state'], value['activeMap'], value['activeMapSha256'], value['lastResult']),
                         ('ACTIVE', OFFICIAL, OFFICIAL_SHA, 'MAP_APPLY_FAILED_ROLLED_BACK'))

    def test_failed_restart_scripts_roll_back_and_a_dead_rollback_relaunch_is_failed(self):
        self.codes['hsmibot-containers.sh'] = 1
        self.apply('home_20261110')
        self.manager.tick()
        self.manager.tick()  # the Gateway restart failed: rolled back and relaunched (that also fails)
        self.manager.tick()
        self.assert_unchanged()
        value = self.status()
        self.assertEqual((value['state'], value['activeMap'], value['lastResult']),
                         ('FAILED', OFFICIAL, 'MAP_APPLY_FAILED_ROLLED_BACK'))

    def test_a_registry_that_does_not_verify_after_the_write_is_restored_without_any_restart(self):
        original = self.manager._registry_raw

        def corrupt(record):
            return original(dict(record, yaml_sha256='0' * 64))
        self.manager._registry_raw = corrupt
        request_id = self.apply('home_20261110')
        self.manager.tick()
        value = self.status()
        self.assertEqual((value['state'], value['lastRequestId'], value['lastResult'], value['activeMap']),
                         ('ACTIVE', request_id, 'MAP_APPLY_FAILED_ROLLED_BACK', OFFICIAL))
        self.assert_unchanged()
        self.assertEqual(self.calls, [])

    def test_a_request_id_is_executed_once_even_across_manager_restarts(self):
        request_id = self.apply('home_20261110')
        self.manager.tick()
        self.launch = (90, FULL)
        self.manager.tick()
        self.assertEqual(self.status()['lastResult'], 'MAP_APPLIED')
        calls, registry = list(self.calls), (self.repo / active_map.CONFIG_REL).read_bytes()
        self.request('SAVE_START', {'x': 0.0, 'y': 0.0, 'yaw': 0.0})  # another request in between
        self.manager.tick()
        for manager in (self.manager, self.make()):
            self.manager = manager
            if manager.state == 'SWITCHING':
                self.activate_after_restart()
            self.wall += 1
            self.apply('home_20261110', request_id=request_id)  # Backend/Gateway retry of the same request
            self.manager.tick()
            value = self.status()
            self.assertEqual((value['lastRequestId'], value['lastResult'], value['state']),
                             (request_id, 'MAP_APPLIED', 'ACTIVE'))
            self.assertEqual(self.calls, calls, 'never switched again')
            self.assertEqual((self.repo / active_map.CONFIG_REL).read_bytes(), registry)

    def test_a_request_interrupted_by_a_manager_restart_is_never_rerun(self):
        request_id = self.request('START_MAPPING')
        self.manager.tick()
        self.manager = self.make()  # restarted while the switch was pending
        self.launch = (95, MAPPING)
        self.manager.tick()
        self.request('START_MAPPING', request_id=request_id)
        self.manager.tick()
        self.assertEqual((self.status()['lastRequestId'], self.status()['lastResult']), (request_id, 'REQUEST_DUPLICATE'))
        self.assertEqual(len(self.calls), 1)


class SaveStartTests(ModeManagerCase):
    def setUp(self):
        super().setUp()
        self.activate()

    def test_free_cell_is_saved_atomically_keeping_the_previous_file(self):
        old = self.write_start()
        (x, y), _ = self.free_cell()
        request_id = self.request('SAVE_START', {'x': x, 'y': y, 'yaw': 1.0})
        self.manager.tick()
        self.assertEqual((self.status()['lastRequestId'], self.status()['lastResult']), (request_id, 'START_SAVED'))
        record = json.loads((self.config / 'start-pose.json').read_text())
        self.assertEqual(record, dict(schema_version='1.0', map_name=OFFICIAL + '.yaml', endpoint_key='FE_INITIAL_POSE',
                                      x=x, y=y, yaw=1.0))
        self.assertEqual((self.config / 'start-pose.json.previous').read_bytes(), old)
        self.assertEqual(self.configured(), 'START_POSE_CONFIGURED')
        self.assertEqual(sorted(p.name for p in self.config.iterdir() if p.name.startswith('.')), [])
        self.assertEqual(self.calls, [])

    def test_not_free_or_outside_is_start_invalid_and_unchanged(self):
        old = self.write_start()
        _, (bx, by) = self.free_cell()
        for x, y in ((bx, by), (500.0, 500.0)):
            self.request('SAVE_START', {'x': x, 'y': y, 'yaw': 0.0})
            self.manager.tick()
            self.assertEqual(self.status()['lastResult'], 'START_INVALID')
            self.assertEqual((self.config / 'start-pose.json').read_bytes(), old)
            self.assertFalse((self.config / 'start-pose.json.previous').exists())

    def test_refused_in_mapping_mode(self):
        self.request('START_MAPPING')
        self.manager.tick()
        self.launch = (60, MAPPING)
        self.manager.tick()
        (x, y), _ = self.free_cell()
        self.request('SAVE_START', {'x': x, 'y': y, 'yaw': 0.0})
        self.manager.tick()
        self.assertEqual(self.status()['lastResult'], 'MODE_MISMATCH')
        self.assertFalse((self.config / 'start-pose.json').exists())


class DeploymentTests(unittest.TestCase):
    def test_unit_runs_unprivileged_as_the_robot_user(self):
        unit = (ROOT / 'ops/bringup/systemd/hsmibot-mode-manager.service').read_text()
        for line in ('User=@USER@', 'WorkingDirectory=@REPO@/ops', 'NoNewPrivileges=yes',
                     'ExecStart=/usr/bin/python3 -B -m robot_ops.mode_manager run'):
            self.assertIn(line, unit)
        directives = [line for line in unit.splitlines() if line and not line.startswith('#')]
        self.assertFalse([line for line in directives if 'sudo' in line or 'root' in line])
        robot = (ROOT / 'ops/bringup/systemd/hsmibot-robot.service').read_text()
        self.assertIn('User=@USER@', robot)

    def test_install_creates_the_mode_directory_with_split_ownership(self):
        text = (ROOT / 'ops/bringup/install.sh').read_text()
        self.assertIn('install -d -m 0755 -o "$USER_NAME" -g "$GROUP_NAME" "$MODE_DIR"', text)
        self.assertIn('install -d -m 0770 -o 10001 -g "$GROUP_NAME" "$MODE_DIR/requests" "$MODE_DIR/pending-maps"', text)
        self.assertIn('hsmibot-mode-manager.service', text)

    def test_manager_source_never_uses_a_shell_or_privilege_escalation(self):
        source = (ROOT / 'ops/robot_ops/mode_manager.py').read_text()
        for forbidden in ('shell=True', 'os.system', 'os.popen', "'sudo'", "'docker'", 'eval(', ' exec('):
            self.assertNotIn(forbidden, source)


if __name__ == '__main__':
    unittest.main()
