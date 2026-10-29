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

Transfer `ops/tests/test_{active_map,bringup,demo_motion_safety,full_map_default,inspection,registered_map_launch,stationary_launch,stationary_runtime,stationary_wait_agent,supervision}.py`.
The archived `ops/tests/test_isolated_wait_agent.py` is transferred to
`ros2_ws/src/robot_agent/test/test_isolated_wait_agent.py`; its passive parser
check moves to `ops/tests/test_inspection.py`.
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

## Final transfer manifest

Every row below comes from the pinned archive commit. “Adapted” means the
transport-neutral catalog/fixtures changed, or the Agent test moved as described
above. No complete directory was imported. The classroom 3 map pair was already
on this branch at `10eb508`; classroom 2 is unchanged from main.

| Destination path | Transfer |
| --- | --- |
| `ops/config/profiles.json` | Adapted |
| `ops/robot_ops/__init__.py` | Unchanged |
| `ops/robot_ops/__main__.py` | Adapted |
| `ops/robot_ops/active_map.py` | Unchanged |
| `ops/robot_ops/bringup.py` | Adapted |
| `ops/robot_ops/inspection.py` | Adapted |
| `ops/robot_ops/stationary_runtime.py` | Unchanged |
| `ops/robot_ops/supervision.py` | Adapted |
| `ops/tests/test_active_map.py` | Unchanged |
| `ops/tests/test_bringup.py` | Adapted |
| `ops/tests/test_demo_motion_safety.py` | Unchanged |
| `ops/tests/test_full_map_default.py` | Unchanged |
| `ops/tests/test_inspection.py` | Adapted |
| `ops/tests/test_registered_map_launch.py` | Unchanged |
| `ops/tests/test_stationary_launch.py` | Unchanged |
| `ops/tests/test_stationary_runtime.py` | Unchanged |
| `ops/tests/test_stationary_wait_agent.py` | Unchanged |
| `ops/tests/test_supervision.py` | Adapted |
| `ros2_ws/src/bringup/launch/hsmibot_stationary.launch.py` | Unchanged |
| `ros2_ws/src/navigation/config/active-map.json` | Unchanged |
| `ros2_ws/src/navigation/launch/hsmibot_registered_map.launch.py` | Unchanged |
| `ros2_ws/src/navigation/launch/include/bringup.launch.py` | Unchanged |
| `ros2_ws/src/robot_agent/robot_agent/agent_node.py` | Adapted |
| `ros2_ws/src/robot_agent/robot_agent/isolated_wait.py` | Unchanged |
| `ros2_ws/src/robot_agent/robot_agent/request_pipeline.py` | Unchanged |
| `ros2_ws/src/robot_agent/robot_agent/wait_only_test_node.py` | Unchanged |
| `ros2_ws/src/robot_agent/setup.py` | Unchanged |
| `ros2_ws/src/robot_agent/test/test_isolated_wait_agent.py` | Adapted |
| `scripts/robot-down` | Unchanged |
| `scripts/robot-map` | Unchanged |
| `scripts/robot-ops` | Unchanged |
| `scripts/robot-stationary` | Unchanged |
| `scripts/robot-status` | Unchanged |
| `scripts/robot-up` | Unchanged |

New port-specific source: `ops/tests/test_port_boundaries.py` verifies transport
exclusion, MINIMAL source closure, inactive execution, the stationary launch graph,
and both map pairs. This report is new documentation.

## Expanded Agent local import closure

The following closure was derived with AST from absolute and relative imports;
optional imports are included conservatively. External Python/ROS dependencies
are listed in the capability table above. All files other than the explicitly
ported Agent files already existed on main.

`robot_agent.wait_only_test_node` (10 local Python files):

```text
ros2_ws/src/robot_agent/robot_agent/__init__.py
ros2_ws/src/robot_agent/robot_agent/dispatcher.py
ros2_ws/src/robot_agent/robot_agent/isolated_wait.py
ros2_ws/src/robot_agent/robot_agent/models.py
ros2_ws/src/robot_agent/robot_agent/registry.py
ros2_ws/src/robot_agent/robot_agent/request_pipeline.py
ros2_ws/src/robot_agent/robot_agent/steps/__init__.py
ros2_ws/src/robot_agent/robot_agent/steps/base.py
ros2_ws/src/robot_agent/robot_agent/steps/condition.py
ros2_ws/src/robot_agent/robot_agent/wait_only_test_node.py
```

`robot_agent.agent_node` (41 local Python files):

```text
ros2_ws/src/robot_agent/robot_agent/__init__.py
ros2_ws/src/robot_agent/robot_agent/adapters/__init__.py
ros2_ws/src/robot_agent/robot_agent/adapters/environment.py
ros2_ws/src/robot_agent/robot_agent/adapters/espeak_dynamic_tts.py
ros2_ws/src/robot_agent/robot_agent/adapters/face_recognition_result.py
ros2_ws/src/robot_agent/robot_agent/adapters/mjpeg_stream.py
ros2_ws/src/robot_agent/robot_agent/adapters/motion_result.py
ros2_ws/src/robot_agent/robot_agent/adapters/nav2_navigation.py
ros2_ws/src/robot_agent/robot_agent/adapters/navigation.py
ros2_ws/src/robot_agent/robot_agent/adapters/notification.py
ros2_ws/src/robot_agent/robot_agent/adapters/ros_camera.py
ros2_ws/src/robot_agent/robot_agent/adapters/serial_environment.py
ros2_ws/src/robot_agent/robot_agent/adapters/text_command.py
ros2_ws/src/robot_agent/robot_agent/adapters/vision_result.py
ros2_ws/src/robot_agent/robot_agent/adapters/voice_command.py
ros2_ws/src/robot_agent/robot_agent/adapters/wonderecho_i2c.py
ros2_ws/src/robot_agent/robot_agent/adapters/wonderecho_preset_audio.py
ros2_ws/src/robot_agent/robot_agent/agent_node.py
ros2_ws/src/robot_agent/robot_agent/dispatcher.py
ros2_ws/src/robot_agent/robot_agent/models.py
ros2_ws/src/robot_agent/robot_agent/planners/__init__.py
ros2_ws/src/robot_agent/robot_agent/planners/wall_following.py
ros2_ws/src/robot_agent/robot_agent/planners/zigzag.py
ros2_ws/src/robot_agent/robot_agent/registry.py
ros2_ws/src/robot_agent/robot_agent/request_pipeline.py
ros2_ws/src/robot_agent/robot_agent/resolvers/__init__.py
ros2_ws/src/robot_agent/robot_agent/resolvers/endpoint.py
ros2_ws/src/robot_agent/robot_agent/resolvers/zone.py
ros2_ws/src/robot_agent/robot_agent/steps/__init__.py
ros2_ws/src/robot_agent/robot_agent/steps/base.py
ros2_ws/src/robot_agent/robot_agent/steps/communicate.py
ros2_ws/src/robot_agent/robot_agent/steps/condition.py
ros2_ws/src/robot_agent/robot_agent/steps/execute_action.py
ros2_ws/src/robot_agent/robot_agent/steps/navigate.py
ros2_ws/src/robot_agent/robot_agent/steps/notify.py
ros2_ws/src/robot_agent/robot_agent/steps/sense_and_detect.py
ros2_ws/src/robot_agent/robot_agent/world_model/__init__.py
ros2_ws/src/robot_agent/robot_agent/world_model/loader.py
ros2_ws/src/robot_agent/robot_agent/world_model/models.py
ros2_ws/src/robot_agent/robot_agent/world_model/store.py
ros2_ws/src/robot_agent/robot_agent/world_model/zone_manager.py
```

## Verification evidence

All checks used source, temporary fixtures, AST evaluation and fake ROS/Docker
interfaces. No Docker daemon, ROS node, Nav2, hardware, live gateway or MQTT client
was started or contacted. `robot-status`/doctor/supervision were exercised only
with injected systems, not against the host.

- `PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=ops python3 -m unittest discover -s ops/tests`
  — 195 passing offline tests.
- `PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=ros2_ws/src/robot_agent python3 -m unittest discover -s ros2_ws/src/robot_agent/test -p test_isolated_wait_agent.py`
  — 14 passing offline tests, including normal Agent behavior with fake adapters.
- The new map registry matches both YAML/image SHA256 values. Both canonical and
  backup YAMLs resolve to their own PGM. The fake Nav2 include-chain test proves
  FULL selects classroom 3 and passes `autostart=false` to localization and
  navigation lifecycle managers; tampering fails before the include.
- MINIMAL never reads the map registry, references only the isolated Agent
  entrypoint and excludes all navigation/hardware components and optional adapters.
- Up/down have empty action lists and reject activation flags; transport is
  explicitly blocked/unimplemented. The stationary launch graph contains only
  static TF, LiDAR, RF2O, EKF, Aurora camera include and vision worker. No motor
  driver, command publisher, navigation goal, normal Agent or gateway is launched
  by that graph; it still requires explicit hardware opt-in.
- Existing main `robot_gateway`, Dockerfiles, motor drivers and classroom 2 map
  files have no changes. No G1/G4 scripts, staging configurations or WSS images
  were added. Ops code has no import dependency on gateway/WSS/MQTT execution.
- All transferred Python/scripts parse with Python 3.10 grammar; whitespace checks
  pass. One root Git repository, no gitlinks/submodules or nested repositories.
  The preserved untracked file has the same before/after SHA256 and is unstaged.

The default environment has neither pytest nor rclpy. Existing ROS-dependent
pytest integration suites were not run; no package installation or live runtime
validation was attempted. Unit doubles establish source behavior only.

## Remaining blockers

FULL has no verified live executor and cannot report FULL_READY. MQTT transport
and hardware execution are intentionally unimplemented here. MINIMAL is also
not ready for E2E: transport deployment, source/entrypoint enrollment, DDS isolation,
ownership and authenticated correlation remain unverified. Hardware/TF mount
geometry, current map-to-world-model alignment, lifecycle state, scan/pose age,
emergency stop, motor admission/freshness, physical cancellation termination,
disconnect behavior and resource budgets need a separate live acceptance task.
The package-wide Agent manifest still declares Nav2 dependencies; the isolated
entrypoint's runtime import closure is independent of those packages.

## Commits

- `84e5949` — dependency inventory before implementation.
- `93abdda` — Agent pipeline and isolated one-second WAIT (14 offline tests).
- `e55468c` — canonical registered map and disabled lifecycle autostart (12 initial offline tests).
- `cdef84f` — transport-neutral offline bringup/passive inspection (168 offline tests).
- `01742b7` — explicit stationary bringup safeguards (190 offline tests).
- Final boundary/evidence commit follows these commits (195 ops + 14 Agent tests).
