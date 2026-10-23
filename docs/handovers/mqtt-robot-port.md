# Robot bringup/navigation port dependency inventory

Source audit performed before implementation on 2026-10-23.

- Destination: `feat/mqtt-robot-integration`, initial HEAD `10eb508`.
- Main baseline: `origin/main` = `cbe0524af718b11c0f590c65578d4b8ae0726dd0`.
- Legacy source: `archive/wss-g4-before-mqtt` = `7672883b624d0f68bbdb2b553a7790f89643a7a4`.
- The initial destination differs from main only by the classroom 3 YAML/PGM.
- Exactly one root `.git`, no gitlinks, no AGENTS.md found. The untracked
  `tructure"` must remain untracked and byte-for-byte unchanged.

## Dependency closure and transfer decisions

| Entry point / capability | Direct and transitive dependencies | Decision |
| --- | --- | --- |
| `scripts/robot-up`, `robot-status`, `robot-down`, `robot-ops` | `ops/robot_ops/{__init__,__main__,bringup,inspection,supervision,active_map}.py`; `ops/config/profiles.json` | Port explicitly; up/down remain offline, no lifecycle executor. Remove WSS gateway image/config/deployment assumptions from the reports. |
| Passive inspection/supervision | Python stdlib; bounded allowlisted Docker metadata queries; selected `/proc` identity reads; source and device metadata | Preserve bounds, sanitization, freshness, PID reuse checks, singleton/ownership gates. Tests use fake collectors; never query Docker during this task. Recognize existing gateway processes only as legacy conflicts, never as the MQTT transport. |
| FULL localization/navigation | `navigation/launch/hsmibot_registered_map.launch.py` -> `launch/include/bringup.launch.py` -> existing `localization.launch.py`, `navigation_base.launch.py`; existing `config/nav2_params.yaml`, `nav2_controller_dwb.yaml` (TEB remains existing optional code) | Port registered-map launch, autostart propagation fix, `config/active-map.json`; retain existing dependency files rather than copying them. |
| Map identity | `ops/robot_ops/active_map.py`, `scripts/robot-map`, PyYAML; `slam/maps/map_classroom_3_20261023.{yaml,pgm}` | Port registry tooling; classroom 3 already exists on destination. SHA pin YAML and image. No fallback. Preserve existing classroom 2 pair as backup. |
| Nav2 runtime packages | `rclcpp_components`, `nav2_map_server`, `nav2_amcl`, `nav2_lifecycle_manager`, controller/smoother/planner/behaviors/BT/waypoint/velocity smoother plugins, `nav2_common`, launch/launch_ros, ament | External prerequisites only; never launch/install them here. Both lifecycle managers must receive `autostart=false` from registered-map launch. |
| FULL TF/odometry/sensors | Existing controller launch/config, robot description/URDF, robot_localization, RF2O, LiDAR driver/launch, Aurora930 overlay, ROS messages/TF | Retain existing sources. Normal controller launch composes motor driver: not safe for automatic startup. FULL remains blocked pending live executor, motion fence, ownership and hardware verification. |
| Normal Robot Agent | `agent_node.py`, `request_pipeline.py`; existing `models.py`, `dispatcher.py`, `registry.py`, `steps/*`, `adapters/*`, `resolvers/*`, `world_model/*`, `config/world_model.json`; rclpy/std_msgs, Nav2/action/TF, sensor_msgs/cv_bridge/OpenCV/YAML/ament, optional serial/I2C/audio | Port only extracted pipeline and node refactor; all adapter/step/navigation functionality already exists on main. Preserve dispatch/correlation/dedup/busy/cancel behavior. No MQTT or new execution implementation. |
| Isolated CONDITION/WAIT 1s Agent | `wait_only_test_node.py` -> `isolated_wait.py`, `request_pipeline.py`, existing `models.py`, `dispatcher.py`, `registry.py`, `steps/{__init__,base,condition}.py`; package `__init__.py`; rclpy/std_msgs plus stdlib | Port three modules and `setup.py` console entrypoint. No Nav2, TF, camera, motor, world model or optional adapter imports in this closure. Admission allows only integer duration 1, rejects unknown operations/fields and ambiguous JSON before enqueue. |
| Stationary inspection smoke test | `scripts/robot-stationary` -> `ops/robot_ops/stationary_runtime.py` -> active_map; `bringup/launch/hsmibot_stationary.launch.py`; existing controller `config/ekf.yaml`, sllidar_ros2, rf2o_laser_odometry, robot_localization, Aurora930 launch, vision_worker and inference scripts/models | Port explicitly. Separate from FULL/MINIMAL; explicit non-motion hardware opt-in, owned container/PID checks, no RRC/Nav2/normal Agent/Gateway, optional WAIT Agent. Never execute it in this task. Provisional camera TF and deployment paths remain unverified. |
| Installation metadata | existing `bringup/setup.py`, `navigation/setup.py`, `slam/setup.py` glob launch/config/maps; `robot_agent/setup.py`, `package.xml` | Existing globs include new assets. Full Agent manifest is incomplete for optional adapters; isolated source entrypoint avoids them, while package-wide installation still needs manifest prerequisites. |

## Selected offline test sources

Transfer `ops/tests/test_{active_map,bringup,demo_motion_safety,full_map_default,inspection,isolated_wait_agent,registered_map_launch,stationary_launch,stationary_runtime,stationary_wait_agent,supervision}.py`.
Adapt inspection/supervision/bringup fixtures and expectations to the transport-neutral
catalog, retaining behavioral safety tests. Motion tests may inspect the existing
main gateway source with AST/fake publishers; that does not activate or port it.
Existing `robot_agent/test` unit suites cover the normal Agent and navigation.
Add focused port boundary checks for excluded archive paths, maps, and MINIMAL.

## Explicit exclusions

Do not transfer any `robot_gateway` files: its three legacy diffs are staging
extension hooks, not Agent/navigation prerequisites. Existing main gateway code
and historical documentation remain untouched; their presence is not a new MQTT
runtime dependency. Do not transfer `ops/container`, `ops/g4_one_shot.py`, mock
backend, G1/G4/staging configs or credentials, gateway Dockerfiles, gateway
requirements, G1/G4/staging/deployment tests, or old WSS handover instructions.
`minimal_preflight.py` and its tests are not in the required import closure and
encode staging gateway deployment evidence; replace their runtime assumption
with explicit unimplemented transport/isolation gates in the catalog.
Do not copy entire directories, create another checkout/repository or git submodule.

## Acceptance and outstanding deployment limits

Run only offline tests and dry-run up/down/map inspection. Confirm exact map hashes,
YAML image resolution, FULL map selection, MINIMAL dependency closure, rejected
motion and no startup motor publication. Keep FULL_READY/MINIMAL_READY and control
authority false. MQTT transport, live executor, installation/DDS enrollment,
map/world-model alignment, physical TF/localization quality, emergency stop,
command freshness, disconnect and cancellation termination remain unverified.
