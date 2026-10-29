"""SB-01 profile descriptions and passive status; no lifecycle implementation.

Catalog facts are source-audited, not deployment attestations. There is no
executor, activation switch, environment override or persistent state here.
"""

from robot_ops.inspection import InspectionError, _utc_now


# Dependency order is review order only. No entry contains executable commands.
COMPONENTS = (
    dict(name='ros_runtime', full='required', minimal='required', depends_on=(),
         sources=('docker/Dockerfile',), cadence='continuous',
         environment='ROS Humble, Ubuntu 22.04, sourced workspace; approved DDS/RMW',
         readiness='Fresh ROS graph and compatible DDS participants; container presence is insufficient',
         shutdown='External ROS container owner; never stop shared container implicitly',
         conflict='Image CMD is bash; container command may differ; neither image nor container presence proves ROS nodes'),
    dict(name='agent_dependencies', full='required', minimal='required', depends_on=('ros_runtime',),
         sources=('ros2_ws/src/robot_agent/robot_agent/agent_node.py',
                  'ros2_ws/src/robot_agent/package.xml',
                  'ros2_ws/src/robot_agent/config/world_model.json'), cadence='prerequisite',
         environment='Python 3.10; rclpy, Nav2/action messages, TF, sensor_msgs, cv_bridge, OpenCV, YAML, ament; valid World Model',
         readiness='Approved installed import closure and World Model load; no live Nav2/camera required for WAIT',
         shutdown='No independent process',
         conflict='Manifest incompletely declares camera/OpenCV dependencies; no hardware-free Agent mode switch'),
    dict(name='transport', full='required', minimal='required', depends_on=('ros_runtime',),
         sources=(), cadence='continuous',
         environment='MQTT transport and deployment contract are not implemented in this port',
         readiness='Authenticated correlated request/result evidence, identity, freshness and isolation required',
         shutdown='No transport lifecycle implementation',
         conflict='No verified MQTT transport or executor; legacy gateway is not a substitute'),
    dict(name='agent', full='required', minimal='required', depends_on=('agent_dependencies', 'transport'),
         sources=('ros2_ws/src/robot_agent/setup.py', 'ros2_ws/src/robot_agent/robot_agent/agent_node.py'),
         cadence='continuous', environment='Existing ROS container; exact installed console script and sourced Humble/workspace',
         readiness='Owned singleton with fresh request/result transport and explicit idle/execution evidence',
         shutdown='Creator-owned Agent executor only after terminal/idle evidence; close can wait indefinitely',
         conflict='RAM-only dedup; no durable idle query; cancellation unsupported for some step types'),
    dict(name='rrc', full='required', minimal='excluded', depends_on=('ros_runtime',),
         sources=('ros2_ws/src/driver/ros_robot_controller/launch/ros_robot_controller.launch.py',
                  'ros2_ws/src/driver/ros_robot_controller/ros_robot_controller/ros_robot_controller_node.py'),
         cadence='continuous', environment='pyserial, controller SDK/messages, exclusive configured board port',
         readiness='Fresh board telemetry, Backend-only new-motion fence and independent emergency stop verification',
         shutdown='Owned driver; preserve independent emergency stop and safe motor-zero behavior',
         conflict='Constructor writes servo offsets and motor-zero; retain safe zero, but unsolicited servo setup and motion authority need review'),
    dict(name='lidar', full='required', minimal='excluded', depends_on=('ros_runtime',),
         sources=('ros2_ws/src/peripherals/launch/lidar.launch.py',
                  'ros2_ws/src/peripherals/launch/include/sllidar_a1.launch.py'),
         cadence='continuous', environment='need_compile, supported LIDAR_TYPE, correct driver and exclusive /dev/lidar',
         readiness='Fresh bounded-age LaserScan on configured scan topic with correct frame',
         shutdown='Owned driver closes serial', conflict='Hardware model unverified; LD14P unsupported; avoid duplicate base launch'),
    dict(name='odometry_tf', full='required', minimal='excluded', depends_on=('rrc', 'lidar'),
         sources=('ros2_ws/src/driver/controller/launch/controller.launch.py',
                  'ros2_ws/src/driver/controller/launch/odom_publisher.launch.py',
                  'ros2_ws/src/driver/controller/launch/rf2o_laser_odometry.launch.py'),
         cadence='continuous', environment='MACHINE_TYPE, need_compile; robot_description, IMU filter, robot_localization, rf2o',
         readiness='Fresh odom/IMU and unique odom->base_footprint/static TF chain; validate estimator inputs',
         shutdown='Owner of composed base graph after command ingress closed',
         conflict='Controller composes RRC; velocity callbacks publish motor/servo commands; duplicate TF/odom risks'),
    dict(name='localization', full='required', minimal='excluded', depends_on=('odometry_tf', 'lidar'),
         sources=('ros2_ws/src/navigation/launch/include/localization.launch.py',
                  'ros2_ws/src/navigation/config/active-map.json',
                  'ros2_ws/src/robot_agent/config/world_model.json'), cadence='continuous',
         environment='Explicit approved map YAML/image and World Model identity; nav2 map_server/amcl; consistent frames',
         readiness='Map/hash identity, active localization lifecycle, fresh map->odom and bounded pose quality',
         shutdown='Owned localization manager; never reset map/pose as cleanup',
         conflict='Registered occupancy map does not establish World Model/geofence identity or localization readiness'),
    dict(name='navigation', full='required', minimal='excluded', depends_on=('localization',),
         sources=('ros2_ws/src/navigation/launch/hsmibot_registered_map.launch.py',
                  'ros2_ws/src/navigation/launch/include/bringup.launch.py',
                  'ros2_ws/src/navigation/launch/include/navigation_base.launch.py'), cadence='continuous',
         environment='Nav2 plugins/config, need_compile, HOST, MASTER, TF/scan/odom; reviewed command fence',
         readiness='Required lifecycle nodes active; new goals only from authorized Backend via reviewed transport/Agent; startup initiates no movement',
         shutdown='Owned Nav2 graph only after authorized cancellation and proven termination',
         conflict='Registered-map launch excludes base and disables lifecycle autostart; Backend-only authority remains unverified'),
    dict(name='camera', full='required', minimal='excluded', depends_on=('ros_runtime',),
         sources=('deptrum_ws/src/deptrum-ros-driver/launch_aurora930/launch/aurora930_launch.py',),
         cadence='continuous', environment='Sourced deptrum overlay, ARM64 Aurora930 SDK, USB access and reviewed stream options',
         readiness='Fresh RGB header/frame contract on /aurora/rgb/image_raw; USB identity and frame age',
         shutdown='Owned Aurora driver; stop consumers first',
         conflict='Generic depth_camera.launch.py does not select Aurora930; default IR/depth/pointcloud consume resources'),
    dict(name='camera_media', full='on_demand', minimal='excluded', depends_on=('agent', 'camera'),
         sources=('ros2_ws/src/robot_agent/robot_agent/adapters/ros_camera.py',
                  'ros2_ws/src/robot_agent/robot_agent/adapters/mjpeg_stream.py'), cadence='on_demand',
         environment='cv_bridge/OpenCV codecs; writable producer media; approved tailnet IP and port for streaming',
         readiness='Verified capture/codec/storage/stream configuration; live acceptance separately authorized',
         shutdown='Agent closes camera adapter and on-demand MJPEG listener',
         conflict='No capture/video/stream during startup; /health proves listener only; encoding competes with AI'),
    dict(name='arduino', full='on_demand', minimal='excluded', depends_on=('agent',),
         sources=('firmware/arduino_sensor_bridge/arduino_sensor_bridge.ino',
                  'ros2_ws/src/robot_agent/robot_agent/adapters/serial_environment.py'), cadence='on_demand',
         environment='Approved firmware, pyserial, exclusive /dev/arduino at 115200',
         readiness='Fresh valid JSON-line telemetry and uptime; device existence is insufficient',
         shutdown='Agent closes lazily opened serial connection', conflict='Serial opens only on sample; competing serial clients/reset risk'),
    dict(name='environment', full='on_demand', minimal='excluded', depends_on=('arduino',),
         sources=('firmware/arduino_sensor_bridge/arduino_sensor_bridge.ino',
                  'ros2_ws/src/robot_agent/robot_agent/adapters/serial_environment.py'), cadence='on_demand',
         environment='MQ2/MQ135/DHT firmware wiring/calibration and shared Arduino adapter',
         readiness='Fresh mq2_raw/mq135_raw plus valid temperature/humidity availability, not fabricated values',
         shutdown='Shares Agent serial adapter; no separate sensor daemon', conflict='Nullable sensor fields and calibration require explicit capability acceptance'),
    dict(name='voice', full='on_demand', minimal='excluded', depends_on=('agent',),
         sources=('ros2_ws/src/robot_agent/robot_agent/adapters/wonderecho_i2c.py',
                  'ros2_ws/src/robot_agent/robot_agent/adapters/voice_command.py',
                  'ros2_ws/src/robot_agent/robot_agent/adapters/espeak_dynamic_tts.py'), cadence='on_demand',
         environment='smbus2, approved I2C bus/device; separate eSpeak/aplay/ALSA for dynamic speech',
         readiness='Verified transport/phrase configuration; physical recognition/playback acceptance is separate',
         shutdown='Agent closes voice waiters; playback resources remain owned by adapter',
         conflict='No listening/playback probe at startup; I2C opens on operation; missing backend can be tolerated by Agent'),
    dict(name='vision', full='optional', minimal='excluded', depends_on=('camera',),
         sources=('ros2_ws/vision/scripts/vision_worker.py', 'ros2_ws/vision/scripts/infer_person_server.py'),
         cadence='conditional_continuous', environment='ROS system Python plus separate AI venv/NCNN model',
         readiness='Fresh correlated inference results and bounded queue/load',
         shutdown='Worker owns inference subprocesses', conflict='Person detector starts with vision_worker; not needed for WAIT or camera media'),
    dict(name='face_recognition', full='conditional', minimal='excluded', depends_on=('vision',),
         sources=('ros2_ws/vision/scripts/vision_worker.py', 'ros2_ws/vision/scripts/infer_recognition_server.py'),
         cadence='conditional_continuous', environment='Verified detector/embedder/ONNX Runtime, approved gallery and explicit recognition-fps',
         readiness='Deployment selection, model/gallery fingerprints, fresh stable identity decisions and resource budget',
         shutdown='Vision worker terminates recognition child',
         conflict='Recognition defaults disabled; starting worker also starts person inference; deployment unverified'),
    dict(name='backend', full='required', minimal='required', depends_on=('agent', 'transport'),
         sources=(), cadence='continuous',
         environment='Future authenticated MQTT request/result contract; no live transport in this port',
         readiness='Correlated safe E2E result, freshness and no unresolved safety blockers',
         shutdown='Close command ingress before draining execution; preserve uncertain results',
         conflict='MQTT backend integration is unimplemented and unverified'),
)

GATES = (
    ('identity', 'UNVERIFIED', 'IMMUTABLE_CONTAINER_IMAGE_ENROLLMENT_UNVERIFIED'),
    ('singleton', 'UNVERIFIED', 'SINGLETON_AND_LEGACY_CONFLICTS_UNVERIFIED'),
    ('ownership', 'UNVERIFIED', 'ARCHITECTURE_APPROVED_RUNTIME_ENROLLMENT_UNVERIFIED'),
    ('dds', 'UNVERIFIED', 'DDS_RMW_DOMAIN_PEERS_UNVERIFIED'),
    ('storage', 'UNVERIFIED', 'PERSISTENCE_BACKUP_INITIALIZATION_MIGRATION_UNVERIFIED'),
    ('resources', 'UNVERIFIED', 'PI_MEMORY_CGROUP_AND_PROFILE_BUDGET_UNVERIFIED'),
    ('timeouts', 'UNVERIFIED', 'STARTUP_DRAIN_CLEANUP_DEADLINES_UNAPPROVED'),
    ('motion_safety', 'BLOCKED', 'NO_VERIFIED_NON_MOTION_COMMAND_FENCE'),
    ('motion_authority', 'BLOCKED', 'BACKEND_ONLY_NEW_MOTION_AUTHORITY_UNVERIFIED'),
    ('emergency_stop', 'UNVERIFIED', 'INDEPENDENT_ESTOP_AND_SAFE_MOTOR_ZERO_UNVERIFIED'),
    ('command_freshness', 'UNVERIFIED', 'END_TO_END_STALE_MOTION_REJECTION_UNVERIFIED'),
    ('cancellation', 'UNVERIFIED', 'CANCEL_ACK_IS_NOT_CONFIRMED_MOTION_TERMINATION'),
    ('connectivity_loss', 'BLOCKED', 'ACTIVE_MOTION_ON_DISCONNECT_POLICY_UNVERIFIED'),
    ('authorization', 'BLOCKED', 'SB01_OFFLINE_ONLY_NO_LIVE_AUTHORIZATION'),
    ('backend', 'UNVERIFIED', 'NO_AUTHENTICATED_NON_MOTION_E2E_EVIDENCE'),
    ('transport', 'BLOCKED', 'MQTT_TRANSPORT_NOT_IMPLEMENTED'),
    ('minimal_isolation', 'BLOCKED', 'ISOLATED_WAIT_DEPLOYMENT_AND_DDS_BOUNDARY_UNVERIFIED'),
)

# FULL physical-motion acceptance is not a prerequisite for a proven isolated
# WAIT-only test. This changes plan applicability, never grants isolation.
FULL_DEMO_GATES = frozenset(('motion_safety', 'motion_authority', 'emergency_stop',
                             'cancellation', 'connectivity_loss'))


def error_report(code, command, profile=None, exit_code=64):
    return dict(schema_version='1.0', report_kind='simple_bringup', command=command,
                profile=profile, observed_at_utc=_utc_now(), overall_status='BLOCKED',
                readiness_state='BLOCKED', target_readiness=None, full_ready=False, minimal_ready=False,
                backend_command_ready=False, command_ready=False, control_authorized=False,
                lifecycle_enabled=False, dry_run=command in ('up', 'down'), actions=[],
                components=[], gates=[], passive_supervision=None, plan=[],
                blockers=[code], exit_code=exit_code)


def inspect(command, profile='full', supervisor=None):
    if command not in ('up', 'down', 'bringup-status'):
        raise InspectionError('INVALID_COMMAND')
    if profile not in ('full', 'minimal'):
        raise InspectionError('UNKNOWN_PROFILE')
    report = error_report('LIVE_LIFECYCLE_UNAVAILABLE_SB01', command, profile, 2)
    report['target_readiness'] = 'FULL_READY' if profile == 'full' else 'MINIMAL_READY'
    for name, status, code in GATES:
        scope = ('full_demo' if name in FULL_DEMO_GATES else
                 'minimal_test' if name == 'minimal_isolation' else 'both_profiles')
        required = ((scope != 'full_demo' or profile == 'full') and
                    (scope != 'minimal_test' or profile == 'minimal'))
        report['gates'].append(dict(name=name, status=status, code=code,
                                    scope=scope, required_for_profile=required))
    for spec in COMPONENTS:
        row = {key: list(value) if isinstance(value, tuple) else value
               for key, value in spec.items() if key not in ('full', 'minimal')}
        row.update(requirement=spec[profile], source_audit='VERIFIED',
                   audit_scope='repository_source_only', status='UNVERIFIED',
                   observation_state='READINESS_UNVERIFIED',
                   code='NO_APPROVED_COMPONENT_READINESS_PROBE')
        if profile == 'minimal' and row['name'] == 'agent_dependencies':
            row.update(environment='Approved Python 3.10, rclpy/std_msgs and pure Agent pipeline/CONDITION modules',
                       readiness='Installed isolated entrypoint/source identity and DDS; no optional adapters or World Model required',
                       conflict='Source isolation is implemented; installed overlay and DDS/actuator boundary remain unverified',
                       sources=['ros2_ws/src/robot_agent/robot_agent/wait_only_test_node.py',
                                'ros2_ws/src/robot_agent/robot_agent/request_pipeline.py',
                                'ros2_ws/src/robot_agent/robot_agent/isolated_wait.py'])
        if profile == 'minimal' and row['name'] == 'agent':
            row.update(sources=['ros2_ws/src/robot_agent/setup.py',
                                'ros2_ws/src/robot_agent/robot_agent/wait_only_test_node.py'],
                       environment='Explicit robot_agent_wait_only_test_node selection in existing ROS container; never normal Agent entrypoint',
                       readiness='Enrolled test entrypoint/source identity, singleton and isolated request/result DDS graph',
                       conflict='WAIT is noncancellable and bounded to one second; process shutdown/ownership still unverified')
        if row['requirement'] == 'excluded':
            row.update(status='DISABLED', code='EXCLUDED_FROM_MINIMAL_GRAPH')
        elif row['name'] == 'transport':
            row.update(status='BLOCKED', code='MQTT_TRANSPORT_NOT_IMPLEMENTED', source_audit='NOT_IMPLEMENTED')
        elif row['name'] == 'rrc':
            row.update(status='BLOCKED', code='RRC_SERVO_INITIALIZATION_AND_MOTION_FENCE_UNVERIFIED')
        elif row['name'] == 'face_recognition':
            row['code'] = 'CONDITIONAL_DEPLOYMENT_SELECTION_UNVERIFIED'
        if profile == 'full' and row['name'] == 'localization':
            from robot_ops.active_map import inspect as inspect_map
            row['map_selection'] = inspect_map()
            if row['map_selection']['status'] != 'REGISTERED':
                row.update(status='BLOCKED', code=row['map_selection']['code'])
        report['components'].append(row)
    # Descriptive prerequisite order, never a runnable action list. On-demand
    # requirements prepare capability prerequisites, not capture or device I/O.
    selected = [row for row in report['components'] if row['requirement'] in ('required', 'on_demand')]
    report['plan'] = [dict(order=i + 1, component=row['name'],
                           requirement=row['requirement'], depends_on=row['depends_on'],
                           executes=False)
                      for i, row in enumerate(selected)]
    if command == 'bringup-status':
        from robot_ops.supervision import Supervisor
        passive = (supervisor if supervisor is not None else Supervisor()).inspect()
        report['passive_supervision'] = passive
        rows = {row['name']: row for row in report['components']}
        container = passive['container']
        if container is not None:
            rows['ros_runtime']['observation_state'] = 'CONTAINER_RUNNING' if container['running'] else 'CONTAINER_STOPPED'
            if not container['running']:
                rows['ros_runtime'].update(status='BLOCKED', code='ROS_CONTAINER_NOT_RUNNING')
        agent = passive['processes']['agent']
        rows['agent']['observation_state'] = agent['state']
        if agent['state'] in ('PROCESS_STOPPED', 'BLOCKED'):
            rows['agent'].update(status='BLOCKED', code='AGENT_ABSENT_OR_UNSAFE')
        rows['transport']['code'] = 'MQTT_TRANSPORT_NOT_IMPLEMENTED'
        if passive['processes']['gateway']['count']:
            rows['transport'].update(status='BLOCKED', code='LEGACY_GATEWAY_CONFLICT_REQUIRES_REVIEW')
        for finding in passive['findings']:
            if finding['status'] == 'BLOCKED':
                report['blockers'].append(finding['code'])
        if passive['exit_code'] in (64, 70):
            report['blockers'].append('PASSIVE_SUPERVISION_FAILED')
            report['exit_code'] = passive['exit_code']
    report['blockers'] += [row['code'] for row in report['gates']
                           if row['status'] == 'BLOCKED' and row['required_for_profile']]
    report['blockers'] += [row['code'] for row in report['components']
                           if row['status'] == 'BLOCKED' and row['requirement'] != 'excluded']
    report['blockers'] = sorted(set(report['blockers']))
    return report
