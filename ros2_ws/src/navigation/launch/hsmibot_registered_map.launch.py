"""Nav2 process bringup for ONE explicitly pinned map, with actuators excluded.

Reads the same workspace registry as the Host robot-map command by default;
explicit overrides must supply exact YAML/image SHA256 together. Does NOT launch
the legacy base graph, Robot Agent, RRC or motor controller. Nav2 lifecycle autostart is disabled:
this file alone never authorizes goals or declares localization READY.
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
MAP_NAME = re.compile(r'[A-Za-z][A-Za-z0-9_-]{0,63}\.yaml\Z')
SHA = re.compile(r'[0-9a-f]{64}\Z')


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

    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(NAVIGATION_ROOT / 'launch/include/bringup.launch.py')),
        launch_arguments={
            'map': str(path),
            'params_file': str(NAVIGATION_ROOT / 'config/nav2_params.yaml'),
            'namespace': '', 'use_namespace': 'false',
            'autostart': 'false', 'use_sim_time': 'false',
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
        OpaqueFunction(function=_verify_map),
    ])
