"""Nav2 process bringup for ONE explicitly pinned map, with actuators excluded.

Reads the same workspace registry as the Host robot-map command by default;
explicit overrides must supply exact YAML/image SHA256 together. Does NOT launch
the legacy base graph, Robot Agent, RRC or motor controller. Nav2 lifecycle autostart is off unless
requested (`autostart:=true`); this file alone never authorizes goals or declares localization READY.
`start_pose:=auto|true` seeds AMCL from config/start-pose.json (the measured demo start point).
"""

import copy
import hashlib
import importlib.util
import json
import math
import os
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
SHA = re.compile(r'[0-9a-f]{64}\Z')

# One validator for both seeding and Gateway admission, loaded without importing ROS.
_source = Path(__file__).resolve().parents[2] / 'robot_agent/robot_agent/start_pose.py'
_spec = importlib.util.spec_from_file_location('_hsmibot_start_pose', _source)
_validation = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_validation)
start_pose = _validation.start_pose


def seeded_params(params_path, pose, output_dir='/tmp'):
    """Private params copy; None means manual /initialpose, never a fabricated seed."""
    import tempfile
    import yaml
    params = yaml.safe_load(params_path.read_text())
    amcl = params['amcl']['ros__parameters']
    amcl['set_initial_pose'] = pose is not None
    if pose is None:
        amcl.pop('initial_pose', None)
    else:
        amcl['initial_pose'] = dict(x=pose['x'], y=pose['y'], z=0.0, yaw=pose['yaw'])
    raw = yaml.safe_dump(params, sort_keys=False).encode()
    with tempfile.NamedTemporaryFile(prefix='hsmibot-nav2-start-', suffix='.yaml', dir=output_dir, delete=False) as target:
        target.write(raw)
        return Path(target.name)


# Opt-in tuning profiles (docs/navigation-tuning-t04.md). 'default' never rewrites a file.
COSTMAP_PROFILES = {
    'default': None,
    # Inscribed radius of the 0.30 x 0.25 m footprint is 0.125 m, circumscribed ~0.195 m.
    'narrow_passage': dict(inflation_radius=0.25, cost_scaling_factor=6.0),
}
SPEED_PROFILES = {
    'default': None,
    'speed_0_30': dict(max_vel_x=0.30, max_speed_xy=0.30),
}
BRIDGE_MAX_LINEAR_SPEED = 0.5  # minimal_motor_bridge / NavigationGate accepted ceiling


def select_profiles(costmap_arg, speed_arg, env):
    """Launch argument first, then environment, else 'default'. Unknown or unbacked selections fail closed."""
    costmap = costmap_arg or env.get('HSMIBOT_COSTMAP_PROFILE') or 'default'
    speed = speed_arg or env.get('HSMIBOT_SPEED_PROFILE') or 'default'
    if costmap not in COSTMAP_PROFILES:
        raise RuntimeError('HSMIBOT_COSTMAP_PROFILE_REJECTED: unknown profile %r' % costmap)
    if speed not in SPEED_PROFILES:
        raise RuntimeError('HSMIBOT_SPEED_PROFILE_REJECTED: unknown profile %r' % speed)
    if SPEED_PROFILES[speed] is not None:
        # The motor bridge clamp must already allow this speed; DWB alone never raises the physical limit.
        need = SPEED_PROFILES[speed]['max_vel_x']
        raw = env.get('HSMIBOT_MAX_LINEAR_SPEED')
        try:
            limit = float(raw)
        except (TypeError, ValueError):
            limit = float('nan')
        if not (math.isfinite(limit) and need <= limit <= BRIDGE_MAX_LINEAR_SPEED):
            raise RuntimeError('HSMIBOT_SPEED_PROFILE_REJECTED: %s requires HSMIBOT_MAX_LINEAR_SPEED in [%.2f, %.2f], '
                               'got %r' % (speed, need, BRIDGE_MAX_LINEAR_SPEED, raw))
    return costmap, speed


def costmap_params(params, profile):
    """A copy of nav2_params with the profile applied to BOTH costmaps' inflation layers."""
    result = copy.deepcopy(params)
    values = COSTMAP_PROFILES[profile]
    if values:
        for name in ('local_costmap', 'global_costmap'):
            result[name][name]['ros__parameters']['inflation_layer'].update(values)
    return result


def controller_params(params, profile):
    """A copy of the DWB controller params with the profile applied to FollowPath."""
    result = copy.deepcopy(params)
    values = SPEED_PROFILES[profile]
    if values:
        result['controller_server']['ros__parameters']['FollowPath'].update(values)
    return result


def _private_yaml(data, prefix, output_dir='/tmp'):
    import tempfile
    import yaml
    with tempfile.NamedTemporaryFile(prefix=prefix, suffix='.yaml', dir=output_dir, delete=False) as target:
        target.write(yaml.safe_dump(data, sort_keys=False).encode())
        return Path(target.name)


def _sha256(path):
    h = hashlib.sha256()
    with path.open('rb') as inp:
        for part in iter(lambda: inp.read(1024 * 1024), b''):
            h.update(part)
    return h.hexdigest()


def _roots():
    override = os.environ.get('HSMIBOT_ROS_ROOT')
    if override:
        root = Path(override)
        return root / 'src/navigation', root / 'src/slam/maps'
    return NAVIGATION_ROOT, MAP_ROOT


def _verify_map(context):
    try:
        costmap_profile, speed_profile = select_profiles(
            LaunchConfiguration('costmap_profile', default='').perform(context),
            LaunchConfiguration('speed_profile', default='').perform(context), os.environ)
    except RuntimeError as exc:
        print(str(exc), flush=True)
        raise
    nav_root, map_root = _roots()
    map_config, params_source, start_pose_config = MAP_CONFIG, PARAMS_FILE, START_POSE_CONFIG
    if os.environ.get('HSMIBOT_ROS_ROOT'):
        map_config = nav_root / 'config/active-map.json'
        params_source = nav_root / 'config/nav2_params.yaml'
        start_pose_config = nav_root / 'config/start-pose.json'
    if os.environ.get('HSMIBOT_START_POSE'):
        start_pose_config = Path(os.environ['HSMIBOT_START_POSE'])
    yaml_arg = LaunchConfiguration('map_yaml').perform(context)
    y_hash = LaunchConfiguration('map_yaml_sha256').perform(context)
    i_hash = LaunchConfiguration('map_image_sha256').perform(context)
    image_name_registered = None
    if (LaunchConfiguration('full_navigation', default='false').perform(context) == 'true' and
            any((yaml_arg, y_hash, i_hash))):
        # FULL pins exactly the hash-verified registered map; an explicit override is never FULL.
        raise RuntimeError('HSMIBOT_ACTIVE_MAP_VERIFICATION_FAILED: FULL requires the registered active map')
    if not any((yaml_arg, y_hash, i_hash)):
        # Exactly one canonical default, in the workspace bind. Never fall back
        # to a legacy map if the registry is absent, invalid or out of date.
        try:
            config = json.loads(map_config.read_text())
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
            yaml_arg = str(map_root / record['map_name'])
            y_hash, i_hash = record['yaml_sha256'], record['image_sha256']
            image_name_registered = record['image_name']
        except Exception:
            raise RuntimeError('HSMIBOT_ACTIVE_MAP_VERIFICATION_FAILED') from None
    path = Path(yaml_arg)
    if not (MAP_NAME.fullmatch(path.name) and path.parent == map_root and
            SHA.fullmatch(y_hash) and SHA.fullmatch(i_hash) and
            path.is_file() and not path.is_symlink() and _sha256(path) == y_hash):
        raise RuntimeError('HSMIBOT_ACTIVE_MAP_VERIFICATION_FAILED')
    try:
        import yaml
        params = yaml.safe_load(path.read_bytes())
        image_name = params['image']
        image = map_root / image_name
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
    params_file = params_source
    if mode == 'true' or (mode == 'auto' and (start_pose_config.exists() or start_pose_config.is_symlink())):
        try:
            pose = start_pose(start_pose_config, path, params)
            params_file = seeded_params(params_source, pose)
        except Exception as exc:
            if mode == 'true':
                raise RuntimeError('HSMIBOT_START_POSE_VERIFICATION_FAILED: %s' % exc) from None
            params_file = seeded_params(params_source, None)
            print('START_POSE_INVALID LOCALIZATION_UNVERIFIED: %s' % exc, flush=True)
        else:
            print('START_POSE_CONFIGURED LOCALIZATION_UNVERIFIED %s x=%.3f y=%.3f yaw=%.3f' % (pose['endpoint_key'], pose['x'], pose['y'], pose['yaw']), flush=True)
    elif mode == 'auto':
        # Without a measured start point AMCL waits for an operator-set initial pose; nothing is guessed.
        params_file = seeded_params(params_source, None)
        print('START_POSE_UNCONFIGURED LOCALIZATION_UNVERIFIED: AMCL waits for /initialpose; navigation blocked', flush=True)

    import yaml
    controller_file = ''
    if costmap_profile != 'default':
        params_file = _private_yaml(costmap_params(yaml.safe_load(Path(params_file).read_text()), costmap_profile),
                                    'hsmibot-nav2-costmap-')
    if speed_profile != 'default':
        source = nav_root / 'config/nav2_controller_dwb.yaml'
        controller_file = str(_private_yaml(controller_params(yaml.safe_load(source.read_text()), speed_profile),
                                            'hsmibot-nav2-controller-'))
    if costmap_profile != 'default' or speed_profile != 'default':
        print('NAV2_TUNING_PROFILE costmap=%s speed=%s (opt-in, offline-validated only)' %
              (costmap_profile, speed_profile), flush=True)

    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(nav_root / 'launch/include/bringup.launch.py')),
        launch_arguments={
            'map': str(path),
            'params_file': str(params_file),
            'namespace': '', 'use_namespace': 'false',
            'autostart': autostart,
            'use_sim_time': LaunchConfiguration('use_sim_time', default='false'),
            'use_teb': 'false',
            'controller_params_file': controller_file,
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
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        # Empty: HSMIBOT_COSTMAP_PROFILE / HSMIBOT_SPEED_PROFILE, else 'default' (unchanged YAML).
        DeclareLaunchArgument('costmap_profile', default_value=''),
        DeclareLaunchArgument('speed_profile', default_value=''),
        OpaqueFunction(function=_verify_map),
    ])
