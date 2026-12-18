"""In-container probes for scripts/robot-up and robot-status; piped to `python3 - MODE` by docker exec.

  processes  /proc snapshot (pid, ppid, pgid, sid, start ticks, argv); no ROS import.
  preflight  static checks of the sourced Humble workspace: packages, RF2O Robust in the workspace
             install (no /tmp overlay), Humble Collision Monitor, footprint zones, pinned map/START,
             camera driver and vision models.
  runtime    passive rclpy sample of nodes, lifecycle, topic arrival, endpoint ownership and TF. Subscribes
             only to sensor/status topics, never to /full/set_motor, /full/cmd_vel_*, /full/execution_lease
             or the effect request/result topics whose single-owner checks gate motion. Of vision results
             only the status field is kept (no detections or identities).
Prints one JSON object. Never publishes, calls a lifecycle transition, sends a goal or opens a device.
"""

import glob
import json
import os
import sys
import time

WS = '/home/ubuntu/ros2_ws'
NAV2_LIFECYCLE = ('map_server', 'amcl', 'controller_server', 'smoother_server', 'planner_server',
                  'behavior_server', 'bt_navigator', 'waypoint_follower', 'velocity_smoother',
                  'collision_monitor')
VISION_TOPICS = ('/robot_agent/vision/person_detections', '/robot_agent/vision/face_detections',
                 '/robot_agent/vision/face_recognition')
SAMPLED = ('/scan_raw', '/odom_rf2o', '/odom', '/aurora/rgb/image_raw', '/aurora/depth/image_raw',
           '/full/motor_status', '/full/localization_status', '/environment/telemetry') + VISION_TOPICS
MEDIA_STATUS = '/media/capture/status'
SAMPLED += (MEDIA_STATUS,)
TEXT = ('/full/motor_status', '/full/localization_status', '/environment/telemetry', MEDIA_STATUS)
# Introspection only (no subscription): every endpoint the Gateway/bridge single-owner checks rely on.
OWNERSHIP = ('/full/cmd_vel_nav', '/full/cmd_vel_smoothed', '/full/cmd_vel_safe', '/full/set_motor',
             '/full/execution_lease', '/full/motor_status', '/full/disabled_goal_pose') + VISION_TOPICS
OWNERSHIP += (MEDIA_STATUS,)
# Node parameter (wrapper) and ScanPreprocessor rejection code (static library) of the robust build.
RF2O_MARKERS = (b'normalized_beams', b'INSUFFICIENT_VALID_SCAN_COVERAGE')
# Exactly these checks, once each and in this order; robot-up rejects any other result shape.
PREFLIGHT_CHECKS = ('ROS_HUMBLE', 'NO_TMP_OVERLAY', 'LAUNCH_FILES', 'ROS_PACKAGES', 'RF2O_ROBUST_INSTALLED',
                    'COLLISION_MONITOR_HUMBLE', 'FOOTPRINT_ZONES', 'MAP_AND_START', 'VISION_MODELS', 'DEVICES',
                    'MEDIA_CAPTURE')
# Zone half extents (longitudinal, lateral) from base_footprint, in metres.
ZONES = {'stop_zone': (0.20, 0.175), 'slowdown_zone': (0.40, 0.30)}
VISION = (WS + '/vision/.venv/bin/python', WS + '/vision/scripts/vision_worker.py',
          WS + '/vision/models/person/yolo26n_ncnn_model/model.ncnn.param',
          WS + '/vision/models/person/yolo26n_ncnn_model/model.ncnn.bin',
          WS + '/vision/models/face/scrfd_500m/scrfd_500m.onnx',
          WS + '/vision/models/face/recognition/w600k_mbf.onnx')


def full_name(name, namespace):
    return '/' + name if namespace in ('', '/') else namespace.rstrip('/') + '/' + name


def processes(proc='/proc'):
    me, rows = os.getpid(), []
    for name in os.listdir(proc):
        if not name.isdigit() or int(name) == me:
            continue
        pid = int(name)
        try:
            with open('%s/%d/stat' % (proc, pid)) as handle:
                fields = handle.read().rsplit(')', 1)[1].split()
            with open('%s/%d/cmdline' % (proc, pid), 'rb') as handle:
                argv = [part.decode('utf-8', 'replace')[:200] for part in handle.read().split(b'\0') if part]
        except (OSError, ValueError, IndexError):
            continue
        if argv and fields[0] != 'Z':
            rows.append(dict(pid=pid, ppid=int(fields[1]), pgid=int(fields[2]), sid=int(fields[3]),
                             ticks=int(fields[19]), argv=argv[:12]))
    return dict(processes=rows)


def preflight(expected_map):
    """expected_map: the host-verified registered map (robot-up passes active_map.inspect's map_name)."""
    checks = []
    capture_enabled = False
    start_state = None

    def check(code, test):
        try:
            ok, detail = test()
        except Exception as exc:  # A failed check is reported, never fatal to the probe.
            ok, detail = False, '%s: %s' % (type(exc).__name__, str(exc)[:160])
        checks.append(dict(code=code, ok=bool(ok), detail=str(detail)[:200]))

    def humble():
        return (os.environ.get('ROS_DISTRO') == 'humble' and os.path.isfile('/opt/ros/humble/setup.bash'),
                os.environ.get('ROS_DISTRO', 'unset'))

    def no_tmp_overlay():
        found = sorted({path for key in ('AMENT_PREFIX_PATH', 'CMAKE_PREFIX_PATH', 'PYTHONPATH', 'LD_LIBRARY_PATH')
                        for path in os.environ.get(key, '').split(':') if path.startswith('/tmp')})
        return not found, ','.join(found) or 'none'

    def launch_files():
        files = [WS + '/src/bringup/launch/hsmibot_full.launch.py', WS + '/src/bringup/launch/hsmibot_stationary.launch.py',
                 WS + '/src/navigation/launch/hsmibot_registered_map.launch.py']
        missing = [path for path in files if not os.path.isfile(path)]
        return not missing, ','.join(missing) or 'present'

    def packages():
        from ament_index_python.packages import PackageNotFoundError, get_package_prefix
        missing = []
        for name in ('sllidar_ros2', 'rf2o_laser_odometry', 'robot_localization', 'tf2_ros', 'nav2_map_server',
                     'nav2_amcl', 'nav2_controller', 'nav2_planner', 'nav2_bt_navigator', 'nav2_velocity_smoother',
                     'nav2_lifecycle_manager', 'nav2_collision_monitor', 'ros_robot_controller_msgs',
                     'deptrum-ros-driver-aurora930'):
            try:
                get_package_prefix(name)
            except PackageNotFoundError:
                missing.append(name)
        return not missing, ','.join(missing) or 'all found'

    def rf2o_robust():
        from ament_index_python.packages import get_package_prefix
        prefix = get_package_prefix('rf2o_laser_odometry')
        if prefix != WS + '/install/rf2o_laser_odometry':
            return False, 'prefix ' + prefix
        binary = prefix + '/lib/rf2o_laser_odometry/rf2o_laser_odometry_node'
        with open(binary, 'rb') as handle:
            content = handle.read()
        missing = [marker.decode() for marker in RF2O_MARKERS if marker not in content]
        if missing:
            return False, 'installed binary lacks %s: built before robust scan processing' % ','.join(missing)
        root = WS + '/src/rf2o_laser_odometry/'
        sources = [path for pattern in ('src/*.cpp', 'include/rf2o_laser_odometry/*.hpp', 'CMakeLists.txt')
                   for path in glob.glob(root + pattern)]
        if not sources:
            return False, 'RF2O source missing'
        # Markers prove the robust generation; the timestamp proves no newer source is left unbuilt.
        stale = os.path.getmtime(binary) < max(os.path.getmtime(path) for path in sources)
        return not stale, 'install OLDER than RF2O source: rebuild' if stale else 'robust build of current source'

    def collision_monitor():
        from ament_index_python.packages import get_package_share_directory
        import xml.etree.ElementTree as tree
        root = tree.parse(get_package_share_directory('nav2_collision_monitor') + '/package.xml').getroot()
        version = root.findtext('version') or ''
        return version.startswith('1.1.'), 'nav2_collision_monitor ' + version

    def footprint():
        import yaml
        with open(WS + '/src/navigation/config/nav2_params.yaml') as handle:
            params = yaml.safe_load(handle)['collision_monitor']['ros__parameters']
        for zone, (x, y) in ZONES.items():
            if params[zone]['points'] != [x, y, x, -y, -x, -y, -x, y] or params[zone]['max_points'] != 0:
                return False, zone + ' differs from footprint 0.30x0.25'
        return (params['cmd_vel_in_topic'] == '/full/cmd_vel_smoothed' and
                params['cmd_vel_out_topic'] == '/full/cmd_vel_safe'), 'footprint 0.30x0.25 zones'

    def map_and_start():
        # The registered map is verified on its own, so a map without START (after Apply Map) can still start
        # the subsystems; robot-up --approve-live additionally requires START_POSE_CONFIGURED.
        nonlocal start_state
        sys.path.insert(0, WS + '/src/robot_agent')
        from robot_agent import start_pose
        try:
            name = start_pose.registered_map()[0]['map_name']
        except Exception as exc:
            return False, 'ACTIVE_MAP_INVALID %s: %s' % (type(exc).__name__, str(exc)[:140])
        if name != expected_map:
            return False, 'ACTIVE_MAP_INVALID expected %s got %s' % (expected_map, name)
        try:
            state, _ = start_pose.configured_start()
        except Exception as exc:
            message = '%s: %s' % (type(exc).__name__, str(exc)[:140])
            map_error = any(token in str(exc).lower() for token in
                            ('active map', 'map hash', 'map filename', 'map metadata', 'pgm'))
            return False, ('ACTIVE_MAP_INVALID ' if map_error else 'START_POSE_INVALID ') + message
        start_state = state
        return state in ('START_POSE_CONFIGURED', 'START_POSE_UNCONFIGURED'), name + ' ' + state

    def vision():
        missing = [path for path in VISION if not os.path.isfile(path)]
        return not missing, ','.join(missing) or 'venv and models present'

    def devices():
        # LiDAR serial as hard-coded in hsmibot_stationary.launch.py, RRC/Arduino aliases, camera USB.
        missing = [path for path in ('/dev/ttyUSB0', '/dev/rrc', '/dev/arduino', '/dev/bus/usb')
                   if not os.path.exists(path)]
        return not missing, ','.join(missing) or 'present'

    def media_capture():
        nonlocal capture_enabled
        # Disabled by default; old deployments need no new package/configuration.
        value = os.environ.get('HSMIBOT_CAPTURE_ENABLED', 'false')
        if value == 'false':
            return True, 'disabled'
        if value != 'true':
            return False, 'invalid HSMIBOT_CAPTURE_ENABLED; use true or false'
        sys.path.insert(0, WS + '/src/robot_agent')
        try:
            from robot_agent.media.supervision import preflight as capture_preflight
            capture_enabled = capture_preflight()
        except Exception:
            # Credentials can be in exception arguments from third-party code.
            return False, 'capture SSD/config check failed; verify mount, private root and uploader settings'
        return True, 'enabled; SSD/config validated, no camera/HTTP acceptance implied'

    tests = dict(ROS_HUMBLE=humble, NO_TMP_OVERLAY=no_tmp_overlay, LAUNCH_FILES=launch_files, ROS_PACKAGES=packages,
                 RF2O_ROBUST_INSTALLED=rf2o_robust, COLLISION_MONITOR_HUMBLE=collision_monitor,
                 FOOTPRINT_ZONES=footprint, MAP_AND_START=map_and_start, VISION_MODELS=vision, DEVICES=devices,
                 MEDIA_CAPTURE=media_capture)
    for code in PREFLIGHT_CHECKS:
        check(code, tests[code])
    storage = dict(root=os.environ.get('HSMIBOT_CAPTURE_ROOT'),
                   ssd_mount=os.environ.get('HSMIBOT_CAPTURE_SSD_MOUNT')) if capture_enabled else None
    if storage is not None and os.environ.get('HSMIBOT_CAPTURE_HOST_FS_UUID'):
        storage['host_fs_uuid'] = os.environ['HSMIBOT_CAPTURE_HOST_FS_UUID']
    return dict(checks=checks, media_capture_enabled=capture_enabled, media_capture_storage=storage,
                start_pose_state=start_state)


def runtime(window):
    import rclpy
    from lifecycle_msgs.srv import GetState
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import Image, LaserScan
    from std_msgs.msg import String
    from tf2_ros import Buffer, TransformListener

    types = {'/scan_raw': LaserScan, '/odom_rf2o': Odometry, '/odom': Odometry,
             '/aurora/rgb/image_raw': Image, '/aurora/depth/image_raw': Image}
    rclpy.init(args=[])
    node = Node('hsmibot_robot_status', enable_rosout=False, start_parameter_services=False)
    arrivals = {topic: [] for topic in SAMPLED}
    text, vision = {}, {}

    def receiver(topic):
        def received(message):
            arrivals[topic].append(time.monotonic())
            if topic in TEXT:
                # /environment/telemetry (MQ ppm + battery) is ~400 chars; cutting it breaks json.loads.
                text[topic] = message.data[:2000]
            elif topic in VISION_TOPICS:
                try:
                    status = json.loads(message.data).get('status')
                except (ValueError, AttributeError):
                    status = None
                vision[topic] = status if status in ('SUCCEEDED', 'FAILED') else 'INVALID'
        return received

    for topic in SAMPLED:
        # Arrival time only; raw images are never deserialized.
        node.create_subscription(types.get(topic, String), topic, receiver(topic), qos_profile_sensor_data,
                                 raw=topic.startswith('/aurora/'))
    tf = Buffer()
    listener = TransformListener(tf, node, spin_thread=False)
    start = time.monotonic()
    while time.monotonic() - start < window:
        rclpy.spin_once(node, timeout_sec=0.1)
    end = time.monotonic()
    nodes = {}
    for name, namespace in node.get_node_names_and_namespaces():
        full = full_name(name, namespace)
        nodes[full] = nodes.get(full, 0) + 1
    lifecycle = {}
    for name in NAV2_LIFECYCLE:
        client = node.create_client(GetState, '/%s/get_state' % name)
        label = 'unreachable'
        if client.wait_for_service(timeout_sec=1.0):
            future = client.call_async(GetState.Request())
            deadline = time.monotonic() + 2.0
            while not future.done() and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.05)
            if future.done() and future.result() is not None:
                label = future.result().current_state.label
        lifecycle[name] = label
        node.destroy_client(client)
    ownership = {topic: dict(
        publishers=sorted(full_name(i.node_name, i.node_namespace) for i in node.get_publishers_info_by_topic(topic)),
        subscribers=sorted(full_name(i.node_name, i.node_namespace) for i in node.get_subscriptions_info_by_topic(topic)))
        for topic in OWNERSHIP}
    transforms = {pair: bool(tf.can_transform(pair.split('>')[0], pair.split('>')[1], Time()))
                  for pair in ('map>base_footprint', 'odom>base_footprint')}
    topics = {topic: dict(count=len(times), age=None if not times else round(end - times[-1], 3))
              for topic, times in arrivals.items()}
    listener.unregister()
    node.destroy_node()
    rclpy.shutdown()
    return dict(window=window, nodes=nodes, lifecycle=lifecycle, topics=topics, text=text, vision=vision,
                ownership=ownership, transforms=transforms)


def main(argv):
    mode = argv[1] if len(argv) > 1 else ''
    if mode == 'processes':
        result = processes()
    elif mode == 'preflight' and len(argv) == 3:
        result = preflight(argv[2])
    elif mode == 'runtime' and len(argv) == 3:
        result = runtime(float(argv[2]))
    else:
        print(json.dumps(dict(error='USAGE')))
        return 64
    print(json.dumps(result, sort_keys=True))
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
