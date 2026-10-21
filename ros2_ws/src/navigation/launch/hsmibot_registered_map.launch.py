"""Nav2 process bringup for ONE explicitly pinned map, with actuators excluded.

Intended to run only after the Host robot-map command verifies the active map
and supplies exact YAML/image SHA256. Does NOT launch the legacy base graph,
Robot Agent, RRC or motor controller. Nav2 lifecycle autostart is disabled:
this file alone never authorizes goals or declares localization READY.
"""

import hashlib
import os
from pathlib import Path
import re

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

NAVIGATION_ROOT = Path('/home/ubuntu/ros2_ws/src/navigation')
MAP_ROOT = Path('/home/ubuntu/ros2_ws/src/slam/maps')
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
                not image.is_file() or image.is_symlink() or _sha256(image) != i_hash):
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
        }.items(),
    )]


def generate_launch_description():
    # No default to map_classroom_2, map_01 or ANY historic map.
    return LaunchDescription([
        DeclareLaunchArgument('map_yaml', default_value=''),
        DeclareLaunchArgument('map_yaml_sha256', default_value=''),
        DeclareLaunchArgument('map_image_sha256', default_value=''),
        OpaqueFunction(function=_verify_map),
    ])
