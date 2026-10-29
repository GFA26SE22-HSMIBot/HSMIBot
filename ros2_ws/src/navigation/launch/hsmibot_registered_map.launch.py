"""Nav2 process bringup for ONE explicitly pinned map, with actuators excluded.

Reads the same workspace registry as the Host robot-map command by default;
explicit overrides must supply exact YAML/image SHA256 together. Does NOT launch
the legacy base graph, Robot Agent, RRC or motor controller. Nav2 lifecycle autostart is off unless
requested (`autostart:=true`); this file alone never authorizes goals or declares localization READY.
`start_pose:=auto|true` seeds AMCL from config/start-pose.json (the measured demo start point).
"""

import hashlib
import json
from pathlib import Path
import re

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

NAVIGATION_ROOT = Path('/home/ubuntu/ros2_ws/src/navigation')
MAP_ROOT = Path('/home/ubuntu/ros2_ws/src/slam/maps')
MAP_CONFIG = NAVIGATION_ROOT / 'config/active-map.json'
START_POSE_CONFIG = NAVIGATION_ROOT / 'config/start-pose.json'
PARAMS_FILE = NAVIGATION_ROOT / 'config/nav2_params.yaml'
MAP_NAME = re.compile(r'[A-Za-z][A-Za-z0-9_-]{0,63}\.yaml\Z')
ENDPOINT_KEY = re.compile(r'[A-Za-z0-9_-]{1,64}\Z')
SHA = re.compile(r'[0-9a-f]{64}\Z')


def _pgm_size(path):
    """Width and height from a binary/ASCII PGM header (comments allowed)."""
    tokens, data = [], path.read_bytes()[:4096]
    for line in data.split(b'\n'):
        line = line.split(b'#', 1)[0]
        tokens.extend(line.split())
        if len(tokens) >= 3:
            break
    if len(tokens) < 3 or tokens[0] not in (b'P2', b'P5'):
        raise ValueError('unsupported map image')
    return int(tokens[1]), int(tokens[2])


def start_pose(config_path, map_path, map_params):
    """The measured start pose for this exact map, or ValueError. Bounds come from the map image."""
    import math
    value = json.loads(config_path.read_text())
    if (set(value) != {'schema_version', 'map_name', 'endpoint_key', 'x', 'y', 'yaw'} or
            value['schema_version'] != '1.0' or value['map_name'] != map_path.name or
            not isinstance(value['endpoint_key'], str) or not ENDPOINT_KEY.fullmatch(value['endpoint_key'])):
        raise ValueError('invalid start pose record')
    x, y, yaw = value['x'], value['y'], value['yaw']
    if not all(type(v) in (int, float) and math.isfinite(v) for v in (x, y, yaw)) or abs(yaw) > math.pi:
        raise ValueError('invalid start pose value')
    width, height = _pgm_size(map_path.parent / map_params['image'])
    resolution = float(map_params['resolution'])
    ox, oy = float(map_params['origin'][0]), float(map_params['origin'][1])
    if not (ox <= x <= ox + width * resolution and oy <= y <= oy + height * resolution):
        raise ValueError('start pose outside the map')
    return dict(x=float(x), y=float(y), yaw=float(yaw), endpoint_key=value['endpoint_key'])


def seeded_params(params_path, pose, output_dir='/tmp'):
    """Copy of the Nav2 params with AMCL seeded at the start pose; the source file is never edited."""
    import hashlib as _hashlib
    import yaml
    params = yaml.safe_load(params_path.read_text())
    amcl = params['amcl']['ros__parameters']
    amcl['set_initial_pose'] = True
    amcl['initial_pose'] = dict(x=pose['x'], y=pose['y'], z=0.0, yaw=pose['yaw'])
    raw = yaml.safe_dump(params, sort_keys=False).encode()
    target = Path(output_dir) / ('hsmibot-nav2-start-' + _hashlib.sha256(raw).hexdigest()[:16] + '.yaml')
    target.write_bytes(raw)
    return target


def _sha256(path):
    h = hashlib.sha256()
    with path.open('rb') as inp:
        for part in iter(lambda: inp.read(1024 * 1024), b''):
            h.update(part)
    return h.hexdigest()


def _verify_map(context):
    yaml_arg = LaunchConfiguration('map_yaml').perform(context)
    y_hash = LaunchConfiguration('map_yaml_sha256').perform(context)
    i_hash = LaunchConfiguration('map_image_sha256').perform(context)
    image_name_registered = None
    if not any((yaml_arg, y_hash, i_hash)):
        # Exactly one canonical default, in the workspace bind. Never fall back
        # to a legacy map if the registry is absent, invalid or out of date.
        try:
            config = json.loads(MAP_CONFIG.read_text())
            if (set(config) != {'schema_version', 'active_map'} or
                    config['schema_version'] != '1.0'):
                raise ValueError('invalid registry')
            record = config['active_map']
            if set(record) != {'map_name', 'image_name', 'yaml_sha256', 'image_sha256'}:
                raise ValueError('invalid record')
            if not all(isinstance(value, str) for value in record.values()):
                raise ValueError('invalid value')
            if not MAP_NAME.fullmatch(record['map_name']):
                raise ValueError('invalid map name')
            yaml_arg = str(MAP_ROOT / record['map_name'])
            y_hash, i_hash = record['yaml_sha256'], record['image_sha256']
            image_name_registered = record['image_name']
        except Exception:
            raise RuntimeError('HSMIBOT_ACTIVE_MAP_VERIFICATION_FAILED') from None
    path = Path(yaml_arg)
    if not (MAP_NAME.fullmatch(path.name) and path.parent == MAP_ROOT and
            SHA.fullmatch(y_hash) and SHA.fullmatch(i_hash) and
            path.is_file() and not path.is_symlink() and _sha256(path) == y_hash):
        raise RuntimeError('HSMIBOT_ACTIVE_MAP_VERIFICATION_FAILED')
    try:
        import yaml
        params = yaml.safe_load(path.read_bytes())
        image_name = params['image']
        image = MAP_ROOT / image_name
        if (not isinstance(image_name, str) or image_name != Path(image_name).name or
                image.suffix.lower() not in ('.pgm', '.png', '.jpg', '.jpeg') or
                not image.is_file() or image.is_symlink() or _sha256(image) != i_hash or
                (image_name_registered is not None and image_name != image_name_registered)):
            raise ValueError('invalid image')
    except Exception:
        raise RuntimeError('HSMIBOT_ACTIVE_MAP_VERIFICATION_FAILED') from None

    autostart = LaunchConfiguration('autostart', default='false').perform(context)
    mode = LaunchConfiguration('start_pose', default='false').perform(context)
    if autostart not in ('true', 'false') or mode not in ('false', 'auto', 'true'):
        raise RuntimeError('HSMIBOT_INVALID_BRINGUP_FLAG')
    params_file = PARAMS_FILE
    if mode == 'true' or (mode == 'auto' and START_POSE_CONFIG.is_file()):
        try:
            pose = start_pose(START_POSE_CONFIG, path, params)
            params_file = seeded_params(PARAMS_FILE, pose)
        except Exception:
            raise RuntimeError('HSMIBOT_START_POSE_VERIFICATION_FAILED') from None
        print('HSMIBOT_START_POSE %s x=%.3f y=%.3f yaw=%.3f' % (pose['endpoint_key'], pose['x'], pose['y'], pose['yaw']), flush=True)
    elif mode == 'auto':
        # Without a measured start point AMCL waits for an operator-set initial pose; nothing is guessed.
        print('HSMIBOT_START_POSE_UNCONFIGURED: AMCL waits for /initialpose', flush=True)

    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(NAVIGATION_ROOT / 'launch/include/bringup.launch.py')),
        launch_arguments={
            'map': str(path),
            'params_file': str(params_file),
            'namespace': '', 'use_namespace': 'false',
            'autostart': autostart, 'use_sim_time': 'false',
            'use_teb': 'false',
            'full_navigation': LaunchConfiguration('full_navigation', default='false'),
        }.items(),
    )]


def generate_launch_description():
    # Empty arguments select the registry, never an embedded map filename.
    return LaunchDescription([
        DeclareLaunchArgument('map_yaml', default_value=''),
        DeclareLaunchArgument('map_yaml_sha256', default_value=''),
        DeclareLaunchArgument('map_image_sha256', default_value=''),
        DeclareLaunchArgument('full_navigation', default_value='false'),
        DeclareLaunchArgument('autostart', default_value='false'),
        DeclareLaunchArgument('start_pose', default_value='false'),
        OpaqueFunction(function=_verify_map),
    ])
