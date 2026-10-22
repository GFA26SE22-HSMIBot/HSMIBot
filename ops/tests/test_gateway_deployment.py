"""Offline deployment tests: temporary fixtures, simulated ROS, no Docker/node calls."""

import ast
import contextlib
import fcntl
import io
import json
import os
from pathlib import Path
import shlex
import stat
import subprocess
import sys
import tempfile
from types import ModuleType, SimpleNamespace
import unittest
from unittest import mock

from robot_ops.inspection import FLAGS, _gateway_mapping, _process_role

ROOT = Path(__file__).resolve().parents[2]
LAUNCHER = ROOT / 'ops/container/gateway-entrypoint.sh'
DOCKERFILE = ROOT / 'docker/robot-gateway.Dockerfile'
SHELL = LAUNCHER.read_text()
EMBEDDED = SHELL.split("<<'GATEWAY_PY'\n", 1)[1].rsplit('\nGATEWAY_PY', 1)[0]
SHIPPED = (ROOT / 'ros2_ws/src/robot_gateway/config/gateway.yaml').read_text()

# Buildx 0.37.1 / BuildKit 0.33.0 docker-driver output, including non-identity
# sections printed by the installed builder. These remain inert evidence.
BUILDX_METADATA = '''Features:
 Automatically load images to the Docker Engine image store: true
 Cache export:                                               true
 Direct push:                                                true
 Docker exporter:                                            true
 Multi-platform build:                                       true
 OCI exporter:                                               true
 Prefer image digest:                                        true
Labels:
 org.mobyproject.buildkit.worker.containerd.namespace: moby
 org.mobyproject.buildkit.worker.containerd.uuid:      bd815456-4dfd-438a-b783-379c56bf4967
 org.mobyproject.buildkit.worker.executor:             containerd
 org.mobyproject.buildkit.worker.hostname:             hsmibot
 org.mobyproject.buildkit.worker.moby.host-gateway-ip: 172.17.0.1
 org.mobyproject.buildkit.worker.network:              host
 org.mobyproject.buildkit.worker.selinux.enabled:      false
 org.mobyproject.buildkit.worker.snapshotter:          overlayfs
GC Policy rule#0:
 All:            false
 Filters:        type==source.local type==exec.cachemount type==source.git.checkout
 Keep Duration:  48h0m0s
 Max Used Space: 3.088GiB
GC Policy rule#1:
 All:            false
 Keep Duration:  1440h0m0s
 Reserved Space: 22.35GiB
 Max Used Space: 175.1GiB
 Min Free Space: 43.77GiB
GC Policy rule#2:
 All:            false
 Reserved Space: 22.35GiB
 Max Used Space: 175.1GiB
 Min Free Space: 43.77GiB
GC Policy rule#3:
 All:            true
 Reserved Space: 22.35GiB
 Max Used Space: 175.1GiB
 Min Free Space: 43.77GiB
'''


def load_launcher():
    module = ModuleType('gateway_deployment_under_test')
    with mock.patch.object(sys, 'path', sys.path[:]):
        exec(compile(EMBEDDED, str(LAUNCHER), 'exec'), module.__dict__)
    return module


def config_module():
    """Execute the actual pure Config class without importing PyYAML or ROS."""
    path = ROOT / 'ros2_ws/src/robot_gateway/robot_gateway/config.py'
    tree = ast.parse(path.read_text())
    tree.body = [node for node in tree.body if
                 isinstance(node, ast.ImportFrom) or
                 (isinstance(node, ast.Import) and all(a.name == 'math' for a in node.names)) or
                 (isinstance(node, ast.ClassDef) and node.name == 'Config')]
    module = ModuleType('robot_gateway.config')
    with mock.patch.dict(sys.modules, {'robot_gateway.config': module}):
        exec(compile(tree, str(path), 'exec'), module.__dict__)
    return module


class DeploymentStructureTests(unittest.TestCase):
    def test_digest_mandatory_no_default_or_mutable_from(self):
        text = DOCKERFILE.read_text()
        self.assertEqual(text.count('ARG GATEWAY_BASE_IMAGE\n'), 2)
        self.assertIn('FROM ${GATEWAY_BASE_IMAGE}\n', text)
        self.assertNotIn('ARG GATEWAY_BASE_IMAGE=', text)
        self.assertIn('USER ubuntu\nRUN /opt/robot-gateway/gateway-entrypoint.sh --verify-image', text)

    def test_build_guard_rejects_tags_malformed_digest_wrong_arch_and_python(self):
        line = next(line for line in DOCKERFILE.read_text().splitlines()
                    if line.startswith('RUN /usr/bin/python3 -B -c'))
        code = shlex.split(line[4:])[3]
        good = 'gfa26se22-hsmibot-humble@sha256:1f21a927b827d0604fe841416ffce3b4c53f05ff858cd68a13fd6ea3c2190eae'
        for ref, machine, version, valid in (
            (good, 'aarch64', (3, 10), True),
            ('gfa26se22-hsmibot-humble:aurora930', 'aarch64', (3, 10), False),
            ('', 'aarch64', (3, 10), False),
            ('gfa26se22-hsmibot-humble@sha256:' + 'a' * 64, 'aarch64', (3, 10), False),
            (good + 'x', 'aarch64', (3, 10), False),
            (good.replace('sha256:', 'sha512:'), 'aarch64', (3, 10), False),
            (good, 'x86_64', (3, 10), False),
            (good, 'aarch64', (3, 13), False),
        ):
            with self.subTest(ref=ref, machine=machine, version=version), \
                    mock.patch('platform.machine', return_value=machine), \
                    mock.patch.object(sys, 'version_info', version), \
                    mock.patch.object(sys, 'argv', ['-c', ref]), \
                    mock.patch('os.path.isfile', return_value=True), \
                    mock.patch('platform.freedesktop_os_release', return_value={'VERSION_ID': '22.04'}):
                with self.assertRaises(SystemExit) as raised:
                    exec(code, {})
                self.assertEqual(raised.exception.code, 0 if valid else 64)

    def test_pinned_install_isolated_no_dependency_resolution(self):
        text = DOCKERFILE.read_text()
        self.assertIn('venv --system-site-packages', text)
        self.assertIn('venv/bin/python -m pip install --no-deps --only-binary=:all:', text)
        self.assertIn('--no-compile --ignore-installed -r', text)
        self.assertNotIn('apt-get', text)
        self.assertNotIn('--upgrade', text)
        requirements = ROOT / 'ros2_ws/src/robot_gateway/requirements-realtime.txt'
        pins = [line for line in requirements.read_text().splitlines() if line and not line.startswith('#')]
        self.assertEqual(len(pins), 7)
        for line in pins:
            self.assertRegex(line, r'^[A-Za-z0-9_-]+==[0-9]+(?:\.[0-9]+)+$')

    def test_separate_overlay_and_explicit_python_console_invocation(self):
        text = DOCKERFILE.read_text()
        self.assertIn('source /opt/ros/humble/setup.bash', text)
        self.assertIn('--install-base /opt/robot-gateway/install', text)
        self.assertNotIn('--symlink-install', text)
        self.assertIn('source /opt/robot-gateway/install/local_setup.bash', SHELL)
        self.assertIn('exec /opt/robot-gateway/venv/bin/python -B - "$@"', SHELL)
        self.assertIn('unset PYTHONHOME PYTHONPATH VIRTUAL_ENV', SHELL)
        self.assertIn("os.execv(str(PYTHON), [str(PYTHON), str(EXECUTABLE)", EMBEDDED)
        # Keep the script in argv[1] so the existing passive inspector recognizes it.
        self.assertEqual(_process_role(['/opt/robot-gateway/venv/bin/python',
                                        '/opt/robot-gateway/install/robot_gateway/lib/robot_gateway/robot_gateway_node',
                                        '--config', '/proc/self/fd/3']), 'gateway')

    def test_default_and_help_actually_exit_without_runtime(self):
        for args in ([], ['--help']):
            result = subprocess.run(['/bin/bash', str(LAUNCHER), *args],
                                    env={'PATH': '/usr/bin:/bin'}, capture_output=True,
                                    text=True, timeout=3, check=False)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertIn('NOT_STARTED', result.stdout)
            self.assertEqual(result.stderr, '')

    def test_unknown_shell_arguments_rejected_without_echo(self):
        for args in (['--evil-secret'], ['--verify-image', 'secret'], ['--help', 'secret']):
            result = subprocess.run(['/bin/bash', str(LAUNCHER), *args],
                                    env={'PATH': '/usr/bin:/bin'}, capture_output=True,
                                    text=True, timeout=3, check=False)
            self.assertEqual(result.returncode, 64)
            self.assertNotIn('secret', result.stdout + result.stderr)

    def test_no_runtime_activation_in_image_or_launcher(self):
        for text in (DOCKERFILE.read_text(), SHELL):
            for forbidden in ('docker run', 'docker exec', 'docker start', 'docker stop',
                              'ros2 launch', 'ros2 run', 'systemctl', 'sudo ',
                              'pip install --upgrade', 'rclpy.init('):
                self.assertNotIn(forbidden, text)
        self.assertIn('CMD ["--help"]', DOCKERFILE.read_text())

    def test_shipped_flags_and_backend_inputs_unchanged_disabled(self):
        mapping = _gateway_mapping(SHIPPED)
        self.assertTrue(all(mapping[f] is False for f in FLAGS))
        for key in ('upload_url', 'token_file', 'ca_file', 'realtime_url',
                    'realtime_token_file', 'realtime_ca_file', 'map_catalog_file'):
            self.assertEqual(mapping[key], '')

    def test_python_310_and_shell_syntax(self):
        ast.parse(EMBEDDED, feature_version=(3, 10))
        ast.parse(Path(__file__).read_text(), feature_version=(3, 10))
        result = subprocess.run(['/bin/bash', '-n', str(LAUNCHER)],
                                capture_output=True, text=True, timeout=3, check=False)
        self.assertEqual(result.returncode, 0, result.stderr)


class DeploymentValidationTests(unittest.TestCase):
    def setUp(self):
        self.module = load_launcher()
        self.temp = tempfile.TemporaryDirectory(prefix='gateway-deployment-')
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.state = self.root / 'state'
        self.media = self.root / 'media'
        self.state.mkdir(mode=0o700)
        self.media.mkdir(mode=0o755)
        self.path = self.root / 'gateway.yaml'
        self.config = _gateway_mapping(SHIPPED)
        self.config.update(state_dir=str(self.state), media_root=str(self.media))
        self.write_config()
        device = self.state.stat().st_dev
        self.device = f'{os.major(device)}:{os.minor(device)}'
        self.mountinfo = ('1 0 0:1 / / rw - overlay overlay rw\n'
                          f'2 1 {self.device} /state {self.state} rw - ext4 /dev/fake rw\n'
                          f'3 1 {self.device} /media {self.media} ro - ext4 /dev/fake rw\n')
        self.args = ['--verify', '--config', str(self.path), '--state-mount',
                     str(self.state), '--media-mount', str(self.media)]
        self.config_patch = mock.patch.dict(sys.modules, {'robot_gateway.config': config_module()})
        self.config_patch.start()
        self.addCleanup(self.config_patch.stop)

    def write_config(self):
        # JSON isn't the launcher's supported grammar: emit simple typed YAML.
        self.path.write_text(''.join(f'{k}: {str(v).lower() if type(v) in (bool, int, float) else chr(39) + v + chr(39)}\n'
                                     for k, v in self.config.items()))

    def storage(self):
        self.module.validate_storage(self.config, str(self.state), str(self.media), self.mountinfo)

    def test_valid_disabled_config_and_persistent_mounts(self):
        self.assertEqual(self.module.validate_config(str(self.path)), self.config)
        self.storage()

    def test_every_enabled_flag_rejected(self):
        for flag in FLAGS:
            self.config[flag] = True
            self.write_config()
            with self.assertRaises(self.module.Rejected):
                self.module.validate_config(str(self.path))
            self.config[flag] = False

    def test_endpoint_or_credentials_rejected_even_with_flags_disabled(self):
        for key in ('upload_url', 'token_file', 'ca_file', 'realtime_url',
                    'realtime_token_file', 'realtime_ca_file'):
            self.config[key] = '/private/secret'
            self.write_config()
            with self.assertRaises(self.module.Rejected):
                self.module.validate_config(str(self.path))
            self.config[key] = ''

    def test_missing_explicit_storage_fields_rejected(self):
        for key in ('state_dir', 'media_root', 'producer_media_root'):
            original = self.config.pop(key)
            self.write_config()
            with self.assertRaises(self.module.Rejected):
                self.module.validate_config(str(self.path))
            self.config[key] = original

    def test_malformed_missing_and_symlink_config_rejected(self):
        for text in ('', 'robot_id: "unfinished\n' + SHIPPED, SHIPPED + 'max_jobs: 1\n'):
            self.path.write_text(text)
            with self.assertRaises(ValueError):
                self.module.validate_config(str(self.path))
        self.path.unlink()
        with self.assertRaises(FileNotFoundError):
            self.module.validate_config(str(self.path))
        self.path.symlink_to(self.root / 'missing')
        with self.assertRaises(FileNotFoundError):
            self.module.validate_config(str(self.path))
        self.path.unlink()
        self.path.symlink_to(self.media)
        with self.assertRaises(self.module.Rejected):
            self.module.validate_config(str(self.path))

    def test_actual_gateway_business_constraints_checked(self):
        for key, value in (('max_jobs', 0), ('poll_seconds', 0), ('map_max_path_points', 1)):
            original = self.config[key]
            self.config[key] = value
            self.write_config()
            with self.assertRaises(ValueError):
                self.module.validate_config(str(self.path))
            self.config[key] = original

    def test_storage_must_exist_without_auto_creation(self):
        self.state.rmdir()
        with self.assertRaises(FileNotFoundError):
            self.storage()
        self.assertFalse(self.state.exists())

    def test_plain_container_storage_and_false_mount_declarations_rejected(self):
        for mountinfo in ('', '1 0 0:1 / / rw - overlay overlay rw\n'):
            self.mountinfo = mountinfo
            with self.assertRaises(self.module.Rejected):
                self.storage()

    def test_volatile_or_unreviewed_filesystems_rejected(self):
        for filesystem in ('overlay', 'tmpfs', 'ramfs', 'nfs', 'fuse'):
            with self.subTest(filesystem=filesystem), self.assertRaises(self.module.Rejected):
                self.module.validate_storage(self.config, str(self.state), str(self.media),
                                             self.mountinfo.replace('ext4', filesystem))

    def test_readonly_state_rejected_and_readonly_media_accepted(self):
        self.storage()
        with self.assertRaises(self.module.Rejected):
            self.module.validate_storage(self.config, str(self.state), str(self.media),
                                         self.mountinfo.replace(f'{self.state} rw', f'{self.state} ro'))
        with self.assertRaises(self.module.Rejected):
            self.module.validate_storage(self.config, str(self.state), str(self.media),
                                         self.mountinfo.replace('/dev/fake rw', '/dev/fake ro'))

    def test_nested_mount_cannot_hide_declared_storage(self):
        nested = self.state / 'nested'
        nested.mkdir(mode=0o700)
        self.config['state_dir'] = str(nested)
        self.mountinfo += f'4 2 0:2 / {nested} rw - tmpfs tmpfs rw\n'
        with self.assertRaises(self.module.Rejected):
            self.storage()

    def test_duplicate_mount_target_rejected(self):
        self.mountinfo += self.mountinfo.splitlines()[1] + '\n'
        with self.assertRaises(self.module.Rejected):
            self.storage()

    def test_state_media_overlap_and_wrong_mount_rejected(self):
        self.config['media_root'] = str(self.state)
        with self.assertRaises(self.module.Rejected):
            self.storage()
        self.config['media_root'] = str(self.media)
        with self.assertRaises(self.module.Rejected):
            self.module.validate_storage(self.config, str(self.media), str(self.state), self.mountinfo)

    def test_unsafe_state_mode_owner_and_media_mode_rejected(self):
        for mode in (0o755, 0o770, 0o777, 0o500):
            self.state.chmod(mode)
            with self.assertRaises(self.module.Rejected):
                self.storage()
        self.state.chmod(0o700)
        with mock.patch.object(self.module.os, 'geteuid', return_value=os.geteuid() + 1):
            with self.assertRaises(self.module.Rejected):
                self.storage()
        self.media.chmod(0o777)
        with self.assertRaises(self.module.Rejected):
            self.storage()

    def test_canonical_paths_reject_traversal_relative_root_and_symlinks(self):
        link = self.root / 'alias'
        link.symlink_to(self.state)
        for path in (str(link), '/', 'relative', str(self.state) + '/',
                     str(self.state) + '/..', str(self.root) + '//state'):
            with self.subTest(path=path), self.assertRaises(self.module.Rejected):
                self.module.canonical(path)

    def test_verification_does_not_mutate_or_execute(self):
        before = {p: (p.read_bytes(), p.stat().st_mtime_ns) for p in self.root.rglob('*') if p.is_file()}
        with mock.patch.object(self.module, 'check_runtime'), \
                mock.patch('builtins.open', mock.mock_open(read_data=self.mountinfo)), \
                mock.patch.object(self.module.os, 'execv', side_effect=AssertionError('execution forbidden')), \
                mock.patch.object(self.module.os, 'memfd_create', side_effect=AssertionError('creation forbidden')), \
                mock.patch.object(self.module.os, 'mkdir', side_effect=AssertionError('mkdir forbidden')), \
                contextlib.redirect_stdout(io.StringIO()) as out:
            self.assertEqual(self.module.main(self.args), 0)
        self.assertIn('NOT_STARTED', out.getvalue())
        self.assertEqual(before, {p: (p.read_bytes(), p.stat().st_mtime_ns) for p in self.root.rglob('*') if p.is_file()})
        self.assertEqual(list(self.state.iterdir()), [])

    def test_argument_injection_duplicates_and_extra_ros_args_rejected(self):
        bad = [[], ['--run'], self.args + ['--ros-args'], self.args + self.args[1:3],
               ['--run;touch /tmp/no'], ['--config', str(self.path)] + self.args,
               self.args[:3] + ['--media-mount', str(self.media), '--state-mount', str(self.state)]]
        with mock.patch.object(self.module, 'check_runtime', side_effect=AssertionError('must reject first')):
            for argv in bad:
                with self.subTest(argv=argv), self.assertRaises(self.module.Rejected):
                    self.module.main(argv)

    def test_image_verification_does_not_require_config_or_start(self):
        with mock.patch.object(self.module, 'check_runtime') as check, \
                mock.patch.object(self.module, 'validate_config', side_effect=AssertionError('unexpected')), \
                mock.patch.object(self.module.os, 'execv', side_effect=AssertionError('execution forbidden')), \
                contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(self.module.main(['--verify-image']), 0)
        check.assert_called_once_with()

    def test_explicit_run_executes_only_mocked_python_with_sealed_disabled_snapshot(self):
        class ExecCaptured(BaseException):
            pass

        def capture(executable, argv):
            self.assertEqual(executable, '/opt/robot-gateway/venv/bin/python')
            self.assertEqual(argv[:3], [executable, str(self.module.EXECUTABLE), '--config'])
            fd = int(argv[3].rsplit('/', 1)[1])
            self.assertTrue(os.get_inheritable(fd))
            snapshot = json.loads(os.read(fd, 65536))
            self.assertEqual(snapshot, self.config)
            # Even if the original YAML changes, the node receives the sealed copy.
            self.path.write_text('upload_enabled: true\n')
            with self.assertRaises(PermissionError):
                os.write(fd, b'changed')
            self.assertTrue(fcntl.fcntl(fd, fcntl.F_GET_SEALS) & fcntl.F_SEAL_WRITE)
            raise ExecCaptured

        with mock.patch.object(self.module, 'check_runtime'), \
                mock.patch('builtins.open', mock.mock_open(read_data=self.mountinfo)), \
                mock.patch.object(self.module.os, 'execv', side_effect=capture) as execute:
            with self.assertRaises(ExecCaptured):
                self.module.main(['--run'] + self.args[1:])
        execute.assert_called_once()


class StorageAliasRegressionTests(unittest.TestCase):
    setUp = DeploymentValidationTests.setUp
    write_config = DeploymentValidationTests.write_config
    storage = DeploymentValidationTests.storage

    def test_same_host_source_two_mounts_rejected(self):
        self.mountinfo = self.mountinfo.replace(f'{self.device} /state ', f'{self.device} /shared ').replace(f'{self.device} /media ', f'{self.device} /shared ')
        with self.assertRaises(self.module.Rejected):
            self.storage()

    def test_parent_child_backing_roots_rejected_both_orders(self):
        original = self.mountinfo
        for state_root, media_root in (('/shared', '/shared/media'), ('/shared/state', '/shared')):
            self.mountinfo = original.replace(f'{self.device} /state ', f'{self.device} {state_root} ').replace(f'{self.device} /media ', f'{self.device} {media_root} ')
            with self.assertRaises(self.module.Rejected):
                self.storage()

    def test_distinct_siblings_same_filesystem_accepted(self):
        self.mountinfo = self.mountinfo.replace(f'{self.device} /state ', f'{self.device} /shared/state ').replace(f'{self.device} /media ', f'{self.device} /shared/media ')
        self.assertNotEqual(self.state.stat().st_ino, self.media.stat().st_ino)
        self.assertIsNone(self.storage())

    def test_backing_root_includes_path_below_mount(self):
        sub = self.state / 'nested'
        sub.mkdir(mode=0o700)
        self.config['state_dir'] = str(sub)
        self.mountinfo = self.mountinfo.replace(f'{self.device} /state ', f'{self.device} /shared ').replace(f'{self.device} /media ', f'{self.device} /shared/nested ')
        with self.assertRaises(self.module.Rejected):
            self.storage()

    def test_same_inode_rejected_even_with_disjoint_reported_roots(self):
        original = self.module.directory_identity
        target = self.state.stat()
        media_info = self.media.stat()
        aliased = []
        def alias(fd):
            result = original(fd)
            if result[:2] == (media_info.st_dev, media_info.st_ino):
                aliased.append(fd)
                return (target.st_dev, target.st_ino, target.st_uid, 0o755)
            return result
        # Pathname stat evidence is consistent with the simulated bind alias.
        real_stat = Path.stat
        def info(path, *args, **kwargs):
            if path == self.media:
                return SimpleNamespace(st_dev=target.st_dev, st_ino=target.st_ino,
                                       st_uid=target.st_uid, st_mode=stat.S_IFDIR | 0o755)
            return real_stat(path, *args, **kwargs)
        with mock.patch.object(self.module, 'directory_identity', side_effect=alias), \
                mock.patch.object(Path, 'stat', info):
            with self.assertRaises(self.module.Rejected):
                self.storage()
        self.assertTrue(aliased)

    def test_malformed_mountinfo_rejected(self):
        original = self.mountinfo
        cases = ['', original.rstrip('\n'), original.replace(' rw - ', ' rw '),
                 original.replace(self.device, 'invalid'),
                 original.replace(f'{self.device} /state ', f'{self.device} /state/../other '),
                 original.replace(f'{self.device} /state ', f'{self.device} /state\\777 '),
                 original.replace(' rw - ', ' rw,ro - '),
                 original.replace('2 1 ', '1 1 '),
                 original.replace(' rw - ', ' rw unknown:1 - '),
                 original.replace(' rw - ', ' rw shared:1 shared:2 - '),
                 original.replace('/state ', '//state '),
                 original.replace(' rw - ', ' rw - - '),
                 original.replace('2 1 ', '2  1 '), original + '\n']
        for text in cases:
            with self.subTest(text=text), self.assertRaises((self.module.Rejected, ValueError)):
                self.module.mount_records(text)

    def test_invalid_mount_roots_reach_path_validation_with_complete_records(self):
        for root in ('/state/../other', '/state\\777'):
            text = self.mountinfo.replace(f'{self.device} /state ', f'{self.device} {root} ')
            fields = text.splitlines()[1].split(' ')
            self.assertEqual(len(fields), 10)
            self.assertEqual(fields[:4], ['2', '1', self.device, root])
            self.assertEqual(fields[6:], ['-', 'ext4', '/dev/fake', 'rw'])
            with self.subTest(root=root), \
                    mock.patch.object(self.module, 'mount_path', wraps=self.module.mount_path) as path:
                with self.assertRaises(self.module.Rejected):
                    self.module.mount_records(text)
                path.assert_any_call(root)

    def test_mountinfo_escapes_and_propagation_fields(self):
        text = '2 1 8:1 /shared\\040root /media\\040root ro shared:4 master:2 - ext4 /dev/fake rw\n'
        record = self.module.mount_records(text)['/media root']
        self.assertEqual(record[3], (8, 1))
        self.assertEqual(record[4], Path('/shared root'))

    def test_mount_device_mismatch_rejected(self):
        self.mountinfo = self.mountinfo.replace(self.device, '999:999')
        with self.assertRaises(self.module.Rejected):
            self.storage()

    def test_descendant_mounts_hiding_db_or_media_rejected(self):
        original = self.mountinfo
        for target in (self.state / 'queue.sqlite3', self.media / 'captures'):
            self.mountinfo = original + f'4 2 0:2 / {target} rw - tmpfs tmpfs rw\n'
            with self.assertRaises(self.module.Rejected):
                self.storage()

    def test_symlink_replacement_during_first_descriptor_walk_rejected(self):
        original = self.module.pinned_directory
        displaced = self.root / 'old-state'
        def replace(path):
            if path == self.state:
                self.state.rename(displaced)
                self.state.symlink_to(displaced, target_is_directory=True)
            return original(path)
        with mock.patch.object(self.module, 'pinned_directory', side_effect=replace):
            with self.assertRaises(OSError):
                self.storage()

    def test_directory_replacement_between_walks_rejected(self):
        original = self.module.pinned_directory
        calls = 0
        def replace(path):
            nonlocal calls
            calls += 1
            if calls == 3:
                self.state.rename(self.root / 'old-state')
                self.state.mkdir(mode=0o700)
            return original(path)
        with mock.patch.object(self.module, 'pinned_directory', side_effect=replace):
            with self.assertRaises(self.module.Rejected):
                self.storage()

    def test_permission_change_between_walks_rejected(self):
        original = self.module.pinned_directory
        calls = 0
        def replace(path):
            nonlocal calls
            calls += 1
            if calls == 3:
                self.state.chmod(0o755)
            return original(path)
        with mock.patch.object(self.module, 'pinned_directory', side_effect=replace):
            with self.assertRaises(self.module.Rejected):
                self.storage()

    def test_mount_replacement_during_validation_rejected_before_exec(self):
        with mock.patch.object(self.module, 'check_runtime'), \
                mock.patch.object(self.module, 'read_mountinfo', side_effect=[self.mountinfo, self.mountinfo +
                    f'4 2 0:2 / {self.state}/queue.sqlite3 rw - tmpfs tmpfs rw\n']), \
                mock.patch.object(self.module.os, 'execv') as execute:
            with self.assertRaises(self.module.Rejected):
                self.module.main(['--run'] + self.args[1:])
        execute.assert_not_called()

    def test_descriptors_closed_on_rejection_and_success(self):
        before = set(os.listdir('/proc/self/fd'))
        self.storage()
        self.assertEqual(set(os.listdir('/proc/self/fd')), before)
        self.mountinfo = self.mountinfo.replace(f'{self.device} /media ', f'{self.device} /state ')
        with self.assertRaises(self.module.Rejected):
            self.storage()
        self.assertEqual(set(os.listdir('/proc/self/fd')), before)

    def test_directory_inspection_never_requests_writes_or_database_access(self):
        original = self.module.os.open
        with mock.patch.object(self.module.os, 'open', wraps=original) as opened:
            self.storage()
        self.assertGreater(opened.call_count, 0)
        for call in opened.call_args_list:
            path, flags = call.args[:2]
            self.assertTrue(flags & os.O_PATH)
            self.assertTrue(flags & os.O_DIRECTORY)
            self.assertFalse(flags & (os.O_WRONLY | os.O_RDWR | os.O_CREAT | os.O_TRUNC))
            self.assertNotIn('.sqlite3', str(path))
            if 'dir_fd' in call.kwargs:
                self.assertTrue(flags & os.O_NOFOLLOW)


class BuildPreflightTests(unittest.TestCase):
    def setUp(self):
        self.path = ROOT / 'ops/container/gateway-build.sh'
        self.shell = self.path.read_text()
        self.code = self.shell.split("<<'BUILD_PY'\n", 1)[1].rsplit('\nBUILD_PY', 1)[0]
        self.module = ModuleType('gateway_build_under_test')
        exec(compile(self.code, str(self.path), 'exec'), self.module.__dict__)
        self.args = ['--preflight', '--base-image', self.module.APPROVED_REF,
                     '--approved-image-id', self.module.APPROVED_ID, '--builder', 'default']
        self.image = dict(Id=self.module.APPROVED_ID, RepoDigests=[self.module.APPROVED_REF],
                          Os='linux', Architecture='arm64')
        self.builder = dict(Name='default', Driver='docker', Nodes=[
            {'Name': 'default', 'Endpoint': 'default', 'Status': 'running',
             'BuildKit version': 'v0.33.0', 'Platforms': 'linux/arm64'}])
        self.store = dict(OSType='linux', Architecture='aarch64', Driver='overlay2', DriverStatus=[])

    def results(self):
        builder = (f"Name:          {self.builder['Name']}\nDriver:        {self.builder['Driver']}\n"
                   'Last Activity: 2026-09-13 08:59:58 +0000 UTC\n\nNodes:\n')
        for node in self.builder['Nodes']:
            builder += ''.join(f'{key + ":":18} {value}\n' for key, value in node.items())
        builder += BUILDX_METADATA
        return [SimpleNamespace(returncode=0, stdout=value, stderr='') for value in
                (json.dumps(self.image), builder, json.dumps(self.store))]

    def test_default_and_help_no_docker_queries(self):
        with mock.patch.object(self.module.subprocess, 'run') as run, \
                contextlib.redirect_stdout(io.StringIO()):
            for argv in ([], ['--help']):
                self.assertEqual(self.module.main(argv), 0)
        run.assert_not_called()
        for args in ([], ['--help']):
            result = subprocess.run(['/bin/bash', str(self.path), *args],
                                    env={'PATH': '/usr/bin:/bin'}, capture_output=True,
                                    text=True, timeout=3, check=False)
            self.assertEqual(result.returncode, 0)
            self.assertIn('NOT_STARTED', result.stdout)

    def test_missing_and_mismatched_approved_id_rejected_before_docker(self):
        for args in (self.args[:3], self.args[:4] + ['sha256:' + '0' * 64] + self.args[5:]):
            with mock.patch.object(self.module.subprocess, 'run') as run:
                with self.assertRaises(self.module.Rejected):
                    self.module.main(args)
                run.assert_not_called()

    def test_shell_invalid_arguments_do_not_query_or_echo_secrets(self):
        # These forms fail grammar validation before query; no Docker mock or
        # executable is needed and no valid preflight is run in this process.
        for argv in (['--secret-value'], ['--build'], ['--help', 'secret-value']):
            result = subprocess.run(['/bin/bash', str(self.path), *argv],
                                    env={'PATH': '/usr/bin:/bin'}, capture_output=True,
                                    text=True, timeout=3, check=False)
            self.assertEqual(result.returncode, 2)
            self.assertIn('PREFLIGHT_REJECTED', result.stderr)
            self.assertNotIn('secret-value', result.stdout + result.stderr)

    def test_mutable_tags_and_unapproved_digests_rejected_before_docker(self):
        for ref in ('gfa26se22-hsmibot-humble:aurora930', self.module.APPROVED_ID,
                    'gfa26se22-hsmibot-humble@sha256:' + '0' * 64):
            args = self.args[:]
            args[2] = ref
            with mock.patch.object(self.module.subprocess, 'run') as run:
                with self.assertRaises(self.module.Rejected):
                    self.module.main(args)
                run.assert_not_called()

    def test_local_missing_or_mismatched_image_id(self):
        for ident in (None, '', 'sha256:' + '0' * 64):
            self.image['Id'] = ident
            with mock.patch.object(self.module.subprocess, 'run', side_effect=self.results()) as run:
                with self.assertRaises(self.module.Rejected):
                    self.module.main(self.args)
                self.assertEqual(run.call_count, 1)

    def test_missing_local_reference_rejected_before_builder_or_build(self):
        with mock.patch.object(self.module.subprocess, 'run', return_value=
                               SimpleNamespace(returncode=1, stdout='', stderr='private')) as run:
            with self.assertRaises(self.module.Rejected):
                self.module.main(['--build'] + self.args[1:])
            self.assertEqual(run.call_count, 1)
            self.assertEqual(run.call_args.args[0][3:5], ('image', 'inspect'))

    def test_wrong_os_or_architecture_rejected(self):
        for key, value in (('Os', 'windows'), ('Architecture', 'amd64')):
            original = self.image[key]
            self.image[key] = value
            with mock.patch.object(self.module.subprocess, 'run', side_effect=self.results()) as run:
                with self.assertRaises(self.module.Rejected):
                    self.module.main(self.args)
                self.assertEqual(run.call_count, 1)
            self.image[key] = original

    def test_empty_missing_or_unapproved_repo_digests_fail_closed(self):
        for digests in (None, [], ['other@sha256:' + 'a' * 64], self.module.APPROVED_REF):
            self.image['RepoDigests'] = digests
            with mock.patch.object(self.module.subprocess, 'run', side_effect=self.results()) as run:
                with self.assertRaises(self.module.Rejected):
                    self.module.main(self.args)
                self.assertEqual(run.call_count, 1)

    def test_invalid_or_missing_builder_name_rejected_without_queries(self):
        for args in (self.args[:-2], self.args[:-1] + [''], self.args[:-1] + ['--bootstrap'],
                     self.args[:-1] + ['name;secret'], self.args[:-1] + ['another']):
            with mock.patch.object(self.module.subprocess, 'run') as run:
                with self.assertRaises(self.module.Rejected):
                    self.module.main(args)
                run.assert_not_called()

    def test_missing_builder_or_docker_command_fails_closed(self):
        for result in (FileNotFoundError(), subprocess.TimeoutExpired('docker', 5),
                       SimpleNamespace(returncode=1, stdout='', stderr='secret')):
            effects = [self.results()[0], result]
            with mock.patch.object(self.module.subprocess, 'run', side_effect=effects) as run:
                with self.assertRaises((self.module.Rejected, OSError, subprocess.TimeoutExpired)):
                    self.module.main(self.args)
                self.assertEqual(run.call_count, 2)

    def test_unsupported_builder_driver_rejected_before_store_or_build(self):
        for driver in ('docker-container', 'remote', 'kubernetes', '', None):
            self.builder['Driver'] = driver
            with mock.patch.object(self.module.subprocess, 'run', side_effect=self.results()) as run:
                with self.assertRaises(self.module.Rejected):
                    self.module.main(['--build'] + self.args[1:])
                self.assertEqual(run.call_count, 2)

    def test_unresolved_or_remote_builder_node_rejected(self):
        for nodes in ([], [{}, {}], [dict(Name='n', Endpoint='tcp://example:2375', Status='running')],
                      [dict(Name='n', Endpoint='default', Status='running')],
                      [dict(Name='n', Endpoint='unix:///var/run/docker.sock', Status='stopped')]):
            self.builder['Nodes'] = nodes
            with mock.patch.object(self.module.subprocess, 'run', side_effect=self.results()) as run:
                with self.assertRaises(self.module.Rejected):
                    self.module.main(self.args)
                self.assertEqual(run.call_count, 2)

    def test_builder_text_ambiguity_and_unsupported_sections_fail_closed(self):
        valid = self.results()[1].stdout
        for text in (valid + 'Endpoint: unix:///var/run/docker.sock\n',
                     valid + 'Labels:\n  Endpoint: unix:///var/run/docker.sock\n',
                     valid + 'Nodes:\n', valid.replace('Nodes:', ' Nodes:'),
                     valid + 'Name: second-node\n', valid.rstrip('\n')):
            responses = self.results()
            responses[1].stdout = text
            with mock.patch.object(self.module.subprocess, 'run', side_effect=responses) as run:
                with self.assertRaises(self.module.Rejected):
                    self.module.main(self.args)
                self.assertEqual(run.call_count, 2)

    def test_realistic_builder_metadata_reaches_final_block_in_both_modes(self):
        for mode in ('--preflight', '--build'):
            with self.subTest(mode=mode), \
                    mock.patch.object(self.module.subprocess, 'run', side_effect=self.results()) as run, \
                    contextlib.redirect_stdout(io.StringIO()) as out:
                self.assertEqual(self.module.main([mode] + self.args[1:]), 2)
            self.assertEqual(run.call_count, 3)
            self.assertEqual(out.getvalue(), 'GATEWAY_BUILD_BLOCKED; BUILDER_LOCAL_ONLY_UNPROVEN; NOT_BUILT\n')
            self.assertNotIn('READY_FOR_BUILD', out.getvalue())
            self.assertEqual([call.args[0][3:5] for call in run.call_args_list[:2]],
                             [('image', 'inspect'), ('buildx', 'inspect')])
            self.assertEqual(run.call_args_list[2].args[0][3], 'info')

    def test_additional_scalar_metadata_and_buildkit_alias_accepted(self):
        valid = self.results()[1].stdout
        for text in (valid, valid.replace('BuildKit version:', 'BuildKit:'),
                     valid.replace('Nodes:\n', 'Description: local builder\n\nNodes:\n'),
                     valid.replace('Features:\n', 'Worker version: stable\nFeatures:\n'),
                     valid.replace('Labels:\n', ' Another supported feature: true\nLabels:\n')):
            with self.subTest(text=text):
                record = self.module.builder_record(text)
                self.assertEqual(record['Name'], 'default')
                self.assertEqual(record['Nodes'][0]['BuildKit'], 'v0.33.0')

    def test_conflicting_header_node_identity_and_aliases_rejected(self):
        valid = self.results()[1].stdout
        for text in (valid.replace('Driver:        docker\n', 'Driver: docker\nDriver: remote\n'),
                     valid.replace('Nodes:\n', 'Name: another\nNodes:\n'),
                     valid.replace('Features:\n', 'Name: second-node\nFeatures:\n'),
                     valid.replace('Features:\n', 'Endpoint: tcp://remote:2375\nFeatures:\n'),
                     valid.replace('Features:\n', 'BuildKit: v0.33.0\nFeatures:\n'),
                     valid.replace('Features:\n', 'Driver: remote\nFeatures:\n'),
                     valid.replace('Features:\n', 'Name : another\nFeatures:\n'),
                     valid.replace('Features:\n', 'Error: unavailable\nFeatures:\n')):
            responses = self.results()
            responses[1].stdout = text
            with self.subTest(text=text), \
                    mock.patch.object(self.module.subprocess, 'run', side_effect=responses) as run:
                with self.assertRaises(self.module.Rejected):
                    self.module.main(self.args)
                self.assertEqual(run.call_count, 2)

    def test_metadata_cannot_supply_or_override_identity(self):
        valid = self.results()[1].stdout
        for section in ('Features:\n', 'Labels:\n', 'GC Policy rule#0:\n'):
            for key, value in (('Name', 'default'), ('Driver', 'docker'), ('Endpoint', 'default'),
                               ('Status', 'running'), ('Platforms', 'linux/arm64'),
                               ('BuildKit version', 'v0.33.0')):
                for text in (valid.replace(section, section + f' {key}: {value}\n'),
                             valid.replace(section, section + f'{key}: {value}\n')):
                    with self.subTest(section=section, key=key), self.assertRaises(self.module.Rejected):
                        self.module.builder_record(text)
        without_endpoint = '\n'.join(line for line in valid.splitlines() if not line.startswith('Endpoint:')) + '\n'
        with self.assertRaises(self.module.Rejected):
            self.module.builder_record(without_endpoint.replace('Labels:\n', 'Labels:\n Endpoint: default\n'))

    def test_unexpected_platforms_rejected_before_store(self):
        node = self.builder['Nodes'][0]
        for platforms in ('linux/amd64', 'linux/arm64, linux/amd64', 'linux/arm64/v8',
                          'linux/arm64*', '', 'unknown'):
            node['Platforms'] = platforms
            with self.subTest(platforms=platforms), \
                    mock.patch.object(self.module.subprocess, 'run', side_effect=self.results()) as run:
                with self.assertRaises(self.module.Rejected):
                    self.module.main(self.args)
                self.assertEqual(run.call_count, 2)

    def test_unexpected_endpoints_and_node_names_rejected_before_store(self):
        node = self.builder['Nodes'][0]
        for key, value in (('Endpoint', 'tcp://remote:2375'), ('Endpoint', 'ssh://remote'),
                           ('Endpoint', 'other-context'), ('Endpoint', 'unix:///tmp/docker.sock'),
                           ('Name', 'another'), ('Status', 'stopped')):
            original = node[key]
            node[key] = value
            with self.subTest(key=key, value=value), \
                    mock.patch.object(self.module.subprocess, 'run', side_effect=self.results()) as run:
                with self.assertRaises(self.module.Rejected):
                    self.module.main(self.args)
                self.assertEqual(run.call_count, 2)
            node[key] = original

    def test_missing_required_node_fields_rejected(self):
        for key in tuple(self.builder['Nodes'][0]):
            value = self.builder['Nodes'][0].pop(key)
            with self.subTest(key=key), self.assertRaises(self.module.Rejected):
                self.module.builder_record(self.results()[1].stdout)
            self.builder['Nodes'][0][key] = value

    def test_duplicate_sections_unscoped_metadata_and_controls_rejected(self):
        valid = self.results()[1].stdout
        for text in (valid + BUILDX_METADATA, valid + 'GC Policy rule#0:\n All: true\n',
                     valid.replace('Features:\n', 'Unknown section:\n'),
                     valid.replace('Features:\n', ' Features:\n'),
                     valid.replace('Labels:\n', 'Nodes:\nLabels:\n'),
                     valid.replace('Cache export:', 'Cache\x1b export:'),
                     valid.replace('docker\n', 'docker\r\n'),
                     valid.replace('docker\n', 'docker\x7f\n')):
            with self.subTest(text=text), self.assertRaises(self.module.Rejected):
                self.module.builder_record(text)

    def test_wrong_selected_builder_rejected(self):
        self.builder['Name'] = 'another'
        with mock.patch.object(self.module.subprocess, 'run', side_effect=self.results()) as run:
            with self.assertRaises(self.module.Rejected):
                self.module.main(self.args)
            self.assertEqual(run.call_count, 2)

    def test_unsupported_or_unresolved_store_rejected(self):
        for key, value in (('Driver', 'unknown'), ('DriverStatus', None),
                           ('Architecture', 'amd64'), ('OSType', 'windows')):
            original = self.store[key]
            self.store[key] = value
            with mock.patch.object(self.module.subprocess, 'run', side_effect=self.results()):
                with self.assertRaises(self.module.Rejected):
                    self.module.main(self.args)
            self.store[key] = original

    def test_local_metadata_never_claims_resolver_guarantee_or_invokes_build(self):
        for mode in ('--preflight', '--build'):
            with mock.patch.object(self.module.subprocess, 'run', side_effect=self.results()) as run, \
                    contextlib.redirect_stdout(io.StringIO()) as out:
                self.assertEqual(self.module.main([mode] + self.args[1:]), 2)
            self.assertIn('BUILDER_LOCAL_ONLY_UNPROVEN', out.getvalue())
            self.assertNotIn('PASS', out.getvalue())
            commands = [call.args[0] for call in run.call_args_list]
            self.assertEqual([cmd[3:5] for cmd in commands[:2]],
                             [('image', 'inspect'), ('buildx', 'inspect')])
            self.assertEqual(commands[2][3], 'info')
            for call in run.call_args_list:
                self.assertEqual(call.args[0][:3], self.module.DOCKER)
                self.assertNotIn('--bootstrap', call.args[0])
                self.assertNotIn('build', call.args[0])
                self.assertNotIn('pull', call.args[0])
                config = call.kwargs['env']['DOCKER_CONFIG']
                if call.args[0][3:5] == ('buildx', 'inspect'):
                    self.assertTrue(Path(config).name.startswith('gateway-build-inspect-'))
                    self.assertFalse(Path(config).exists())
                else:
                    self.assertEqual(config, '/nonexistent')
                self.assertNotIn('shell', call.kwargs)

    def test_builder_client_config_private_empty_and_removed_after_inspection(self):
        configs = []
        response = self.results()[1]
        def inspect(argv, **kwargs):
            config = Path(kwargs['env']['DOCKER_CONFIG'])
            configs.append(config)
            self.assertEqual(stat.S_IMODE(config.stat().st_mode), 0o700)
            self.assertEqual(list(config.iterdir()), [])
            self.assertEqual(kwargs['env']['HOME'], '/nonexistent')
            self.assertEqual(set(kwargs['env']), {'PATH', 'HOME', 'LANG', 'LC_ALL', 'DOCKER_CONFIG'})
            self.assertEqual(argv, self.module.DOCKER + ('buildx', 'inspect', 'default'))
            (config / 'buildx').mkdir()  # Simulate Buildx's local initialization.
            return response
        with mock.patch.object(self.module.subprocess, 'run', side_effect=inspect):
            self.assertEqual(self.module.query(('buildx', 'inspect', 'default'), structured=False), response.stdout)
        self.assertEqual(len(configs), 1)
        self.assertFalse(configs[0].exists())

    def test_builder_client_config_removed_after_query_failure(self):
        configs = []
        def unavailable(argv, **kwargs):
            configs.append(Path(kwargs['env']['DOCKER_CONFIG']))
            raise subprocess.TimeoutExpired('docker', 5)
        with mock.patch.object(self.module.subprocess, 'run', side_effect=unavailable):
            with self.assertRaises(subprocess.TimeoutExpired):
                self.module.query(('buildx', 'inspect', 'default'), structured=False)
        self.assertEqual(len(configs), 1)
        self.assertFalse(configs[0].exists())

    def test_query_rejects_mutating_commands(self):
        with mock.patch.object(self.module.subprocess, 'run') as run:
            for args in (('build', '.'), ('pull', self.module.APPROVED_REF), ('load',)):
                with self.assertRaises(self.module.Rejected):
                    self.module.query(args)
        run.assert_not_called()

    def test_malformed_duplicate_and_oversized_metadata_rejected(self):
        for output in ('not json', '{"Id":1,"Id":2}', 'x' * 65537):
            with mock.patch.object(self.module.subprocess, 'run', return_value=
                                   SimpleNamespace(returncode=0, stdout=output)):
                with self.assertRaises((self.module.Rejected, ValueError)):
                    self.module.main(self.args)

    def test_staging_arguments_cannot_select_unapproved_parent_or_profile(self):
        args = ['--build-staging', '--base-image', self.module.GATEWAY_REF,
                '--approved-image-id', self.module.GATEWAY_ID, '--builder', 'default',
                '--profile', 'g4', '--evidence-dir', '/tmp/unused-staging-evidence']
        for index, value in ((2, 'parent:latest'), (4, 'sha256:' + '0' * 64),
                             (6, 'remote'), (8, 'production'), (10, 'relative')):
            changed = args[:]
            changed[index] = value
            with mock.patch.object(self.module.subprocess, 'run') as run:
                with self.assertRaises(self.module.Rejected):
                    self.module.main(changed)
                run.assert_not_called()

    def test_local_oci_requires_complete_hash_graph_and_pinned_manifest(self):
        import hashlib
        with tempfile.TemporaryDirectory() as tmp:
            layout = Path(tmp)
            (layout / 'blobs/sha256').mkdir(parents=True)
            (layout / 'oci-layout').write_text('{"imageLayoutVersion":"1.0.0"}')
            def put(data):
                raw = json.dumps(data).encode()
                digest = hashlib.sha256(raw).hexdigest()
                (layout / 'blobs/sha256' / digest).write_bytes(raw)
                return dict(digest='sha256:' + digest, size=len(raw))
            layer = put({'example': 'layer bytes'})
            config = put(dict(os='linux', architecture='arm64', rootfs=dict(diff_ids=['sha256:x'])))
            manifest = put(dict(schemaVersion=2, config=config, layers=[layer]))
            (layout / 'index.json').write_text(json.dumps(dict(schemaVersion=2, manifests=[manifest])))
            with self.assertRaises(self.module.Rejected):
                self.module.verify_layout(layout)  # Wrong independently pinned manifest.
            with mock.patch.object(self.module, 'GATEWAY_ID', manifest['digest']):
                self.assertEqual(self.module.verify_layout(layout), manifest['digest'])
                path = layout / 'blobs/sha256' / layer['digest'][7:]
                original = path.read_bytes()
                path.write_bytes(b'x' * len(original))
                with self.assertRaises(self.module.Rejected):
                    self.module.verify_layout(layout)
                path.unlink()
                path.symlink_to(layout / 'oci-layout')
                with self.assertRaises(self.module.Rejected):
                    self.module.verify_layout(layout)

    def test_python_310_shell_syntax_and_dockerfile_gate_notice(self):
        ast.parse(self.code, feature_version=(3, 10))
        result = subprocess.run(['/bin/bash', '-n', str(self.path)],
                                capture_output=True, text=True, timeout=3, check=False)
        self.assertEqual(result.returncode, 0, result.stderr)
        text = DOCKERFILE.read_text()
        self.assertLess(text.index('preflight BEFORE'), text.index('FROM ${'))
        self.assertIn('Builds are currently BLOCKED', text)


class RuntimeImportTests(unittest.TestCase):
    def setUp(self):
        self.module = load_launcher()
        self.pins = (ROOT / 'ros2_ws/src/robot_gateway/requirements-realtime.txt').read_bytes()
        self.versions = dict(line.split('==') for line in self.pins.decode().splitlines()
                             if line and not line.startswith('#'))

    @contextlib.contextmanager
    def runtime(self):
        prefix = self.module.PREFIX
        fake_module = SimpleNamespace(__file__=str(prefix / 'venv/lib/python3.10/site-packages/fake.py'))
        entry = SimpleNamespace(group='console_scripts', name='robot_gateway_node', value='robot_gateway.node:main')
        script = b'#!/usr/bin/python3\n# console_scripts robot_gateway_node\n'
        with mock.patch.object(sys, 'version_info', (3, 10, 12)), \
                mock.patch.object(sys, 'prefix', str(prefix / 'venv')), \
                mock.patch.object(os, 'geteuid', return_value=1000), \
                mock.patch.object(os, 'uname', return_value=SimpleNamespace(machine='aarch64')), \
                mock.patch.object(self.module.ReadOnlySystem, 'read', side_effect=[self.pins, script]), \
                mock.patch.object(self.module.importlib.metadata, 'version', side_effect=self.versions.__getitem__), \
                mock.patch.object(self.module.importlib.metadata, 'distribution', return_value=SimpleNamespace(entry_points=[entry])), \
                mock.patch.object(self.module.importlib, 'import_module', side_effect=lambda name:
                                  SimpleNamespace(__file__=str(prefix / 'install/robot_gateway/lib/python3.10/site-packages/robot_gateway/node.py'))
                                  if name.startswith('robot_gateway.') else fake_module) as imports:
            yield imports, fake_module, entry

    def test_runtime_import_gate_checks_ros_and_full_dependency_closure(self):
        with self.runtime() as (imports, _, _):
            self.module.check_runtime()
            imported = [call.args[0] for call in imports.call_args_list]
            for name in ('rclpy', 'std_msgs.msg', 'nav_msgs.msg', 'geometry_msgs.msg',
                         'tf2_ros', 'yaml', 'robot_gateway.node', 'websockets.asyncio.client',
                         'robot_gateway.map_protocol'):
                self.assertIn(name, imported)

    def test_wrong_interpreter_platform_or_uid_rejected(self):
        for target, attribute, value in ((sys, 'prefix', '/usr'), (sys, 'version_info', (3, 13)),
                                         (os, 'geteuid', lambda: 0),
                                         (os, 'uname', lambda: SimpleNamespace(machine='x86_64'))):
            with self.runtime(), mock.patch.object(target, attribute, value):
                with self.assertRaises(self.module.Rejected):
                    self.module.check_runtime()

    def test_missing_wrong_or_shadowed_dependency_rejected(self):
        with self.runtime(), mock.patch.object(self.module.importlib.metadata, 'version', return_value='0.0'):
            with self.assertRaises(self.module.Rejected):
                self.module.check_runtime()
        with self.runtime(), mock.patch.object(self.module.importlib, 'import_module', side_effect=ImportError('missing')):
            with self.assertRaises(ImportError):
                self.module.check_runtime()
        with self.runtime() as (_, module, _):
            module.__file__ = '/usr/lib/python3/dist-packages/fake.py'
            with self.assertRaises(self.module.Rejected):
                self.module.check_runtime()

    def test_changed_console_entrypoint_rejected(self):
        with self.runtime() as (_, _, entry):
            entry.value = 'robot_agent.node:main'
            with self.assertRaises(self.module.Rejected):
                self.module.check_runtime()


if __name__ == '__main__':
    unittest.main()
