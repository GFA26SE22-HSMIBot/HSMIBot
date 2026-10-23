# SB-01: FULL and MINIMAL simple bringup

**Current SB-02C status: NO-GO for live MINIMAL.** The one-WAIT WSS Mock Backend
and separate staging Gateway launcher/image recipe are implemented and tested
offline. No staging artifact was built/deployed; no runtime/Backend test ran.
Artifact mapping/build approval, installed Agent, DDS peer isolation, trial storage
initialization, resources, creator-owned bounded cleanup and separate one-WAIT
authorization remain required. Production five-flag guards stay unchanged;
robot-up/down remain plans. See [current staging usage and future Mac/Pi sequence](staging-gateway-mock-backend.md).

**SB-02B-PREP source baseline:** isolated WAIT-only Agent source is implemented
behind explicit `robot_agent_wait_only_test_node` selection. Its minimal import
closure is rclpy/std_msgs plus pure Agent modules; normal Agent/World Model/Nav2/
camera imports are not required by that entrypoint. This does not install/start
it or change robot-up/down. Live MINIMAL and Backend E2E remain **NO-GO** pending
deployment identity, DDS/storage/resources, owned cleanup and staging Gateway
approvals. See the [current preparation handover](isolated-minimal-prep.md).
Earlier source-audit rows below describe the normal Agent unless stated otherwise.

SB-01 implements **offline preparation only**. A1/A2 architecture is approved:
one Pi Docker host, Agent in `gfa26se22-hsmibot-ros`, a separate unprivileged
Gateway container, and an on-demand host CLI manager. Runtime enrollment,
lifecycle operations, hardware and production activation are **not approved**.
No daemon, autostart, automatic restart, adoption or container recreation exists.

**SB-02A-FINAL decision (2026-10-20): NO-GO for live MINIMAL bringup and Backend
E2E; GO for offline plans/tests only.** Agent source initialization/one-second
WAIT needs no physical controller/Nav2 server/actuator command, but the Agent is
not isolated to WAIT, lifecycle ownership/stop remains missing and the approved
Gateway launcher rejects Backend configuration. DDS/storage/import/resource
evidence is still missing. FULL motion approval is not a prerequisite for a
proved isolated trial; a separate MINIMAL isolation gate now applies. See the
[concrete gates, exact contexts and future checkpoint sequence](minimal-bringup-go-no-go.md).
Gate JSON now includes `scope` and `required_for_profile`. FULL-only gate evidence
remains visible but is excluded from MINIMAL blockers; MINIMAL isolation and the
Gateway Backend launcher restriction remain explicit blockers. No isolation or
authorization is inferred by this applicability change.

The demo is Backend-driven: only an authorized Backend StepRequest through
Gateway and Agent may create a new motion/navigation task. Terminal use is for
bringup/status/shutdown, diagnostics and maintenance. Independent emergency stop
and safe motor-zero remain required. This is an **unverified acceptance gate**;
see the [alternate motion audit and demo acceptance criteria](backend-driven-demo-acceptance.md).

The eventual product command is `./scripts/robot-up`, defaulting to FULL;
`--minimal` selects a smaller non-motion E2E graph. **Neither starts anything in
SB-01.** The lack of a verified FULL prerequisite never falls back to MINIMAL.

As of 2026-10-23, FULL selects `map_classroom_3_20261023.yaml` from the single
workspace registry `ros2_ws/src/navigation/config/active-map.json`. The localization
row in FULL plan/status reports the verified container path; missing or changed
map files block selection. `hsmibot_registered_map.launch.py` reads that same
registry by default and supplies the YAML to the existing Nav2 map_server/AMCL
include with lifecycle autostart disabled. MINIMAL does not read or load maps.
The [map handover](../../../ops/FULL_BRINGUP_MAP_HANDOVER.md) records path mapping,
offline coverage and exact future verification commands. This prepares map
initialization; `robot-up` retains its BLOCKED/2 offline-only contract.

## Current safe interfaces

From the repository root:

```bash
./scripts/robot-up --json
./scripts/robot-up --minimal --json
./scripts/robot-status --json
./scripts/robot-status --minimal --json
./scripts/robot-down --json
```

Up/down return **2**, label their output DRY-RUN, and do not even query Docker.
Down does not shut down any process. Status is passive and returns BLOCKED/2
because live lifecycle/readiness is unavailable in SB-01; per-component unknowns
remain UNVERIFIED. Invalid arguments/profiles return 64; unexpected errors return
70 with private error text suppressed. `--help` returns 0 without observations.
Keep stdout JSON even on nonzero exit; diagnostics use stderr.

All wrappers call the existing [robot-ops CLI](../../../ops/robot_ops/__main__.py):
equivalently `python3 -B scripts/robot-ops up`, `bringup-status`, or `down`.
Each accepts `--json` and either `--minimal` or `--profile full|minimal`.
No `--execute`, `--live`, `--force`, activation environment variable or executable
command configuration exists. Imports do not initiate inspection or lifecycle.
The host needs Linux Python 3.10+; FULL map verification also uses the existing
`robot-map` dependency PyYAML. Missing PyYAML blocks map verification rather than
selecting a fallback. MINIMAL does not need it for map verification.

The new report kind is `simple_bringup`, schema 1.0. It includes profile, target
readiness, components, dependencies, source references, required environment,
measurable readiness criteria, shutdown owner, conflicts, gates and blockers.
`plan` is descriptive prerequisite order with `executes:false`; `actions` is
always empty. `dry_run` distinguishes up/down from passive status. All ready and
authorization booleans stay false. Source audit VERIFIED means static source
review, not installed imports, hardware or live deployment verification.

Status reuses [03A supervision](../../../ops/robot_ops/supervision.py) without
expanding its command allowlist: fixed local Docker inventory, selected ROS/image
inspection and conditional ROS-container top, plus bounded host `/proc` reads.
Queries use the existing 3 s/64 KiB limits and 8 s scheduling budget. No ROS graph,
hardware, HTTP, DB or credential probe is run. Docker/PID failures cannot prove
absence or singleton. Raw process arguments, environment and secrets are not
printed. `passive_supervision` preserves the separate original 03A schema.

03A scans Gateway candidates only **inside the ROS container**. It does not
inspect the approved separate Gateway placement. This report explicitly says
`SEPARATE_GATEWAY_NOT_INSPECTED_OR_ENROLLED`; a Gateway candidate in the shared
ROS container blocks topology. Image presence never fills this gap.

## Source-derived graphs and subsystem audit

These are **PROPOSED dependency graphs derived from VERIFIED source**, not
executable live startup recipes. No launch below was run for SB-01.

FULL prerequisite order:

1. Approvals/identity/ownership, DDS, storage, resources and motion fencing.
2. ROS runtime and Agent library/World Model prerequisites; Gateway image.
3. Separate Gateway, with subscription/worker readiness before Agent emits results.
4. Agent; independently RRC and LiDAR, then description/IMU/odometry/TF/rf2o.
5. Map server/AMCL localization, then Nav2 lifecycle graph.
6. Aurora RGB producer and prepared on-demand camera media capability.
7. Prepared Arduino/environment and WonderEcho capabilities, opened on demand.
8. Conditional Face Recognition only after explicit deployment/resource acceptance.
9. Authenticated Backend transport and approved safe E2E; command admission last.

Parallel branches in this order are dependencies, not instructions to start all
processes blindly. Base, LiDAR, odometry and Nav2 must be composed once. FULL
includes required on-demand capabilities; it does not initiate capture, streaming,
speech, sampling or movement as a startup readiness test.

MINIMAL has exactly these required catalog entries:

`ros_runtime -> agent_dependencies`; `gateway_image + ros_runtime -> gateway`;
`agent_dependencies + gateway -> agent`; `agent + gateway -> backend`.

The Agent's library closure includes Nav2/action/TF messages, camera/OpenCV
libraries and World Model data because the frozen Agent imports/constructs those
adapters. This does **not** require live Nav2, localization, TF publishers, LiDAR,
camera driver/stream, Arduino, voice or AI for `CONDITION/WAIT`. The Agent creates
a Nav2 adapter node/executor/client, TF listener and camera/result subscriptions;
it has no selectable hardware-free constructor. Serial and WonderEcho I2C open
on operations; the camera adapter subscribes but does not start a camera or HTTP
server. Proving no unsolicited external request can reach this Agent is a gate.

In the following table, command text is **audit evidence only, not live-enabled**.
Continuous entries describe future lifetime; on-demand entries must not be
activated just to satisfy startup. FULL readiness requires their prerequisites
and separately authorized capability acceptance.

| Subsystem / source evidence | Actual entrypoint and dependencies | Readiness / shutdown / disposition |
|---|---|---|
| ROS/Humble: [Dockerfile](../../../docker/Dockerfile) | Image CMD is `/bin/bash`; `.bashrc` sources Humble/workspace for relevant interactive shells. SB-01 selected read-only Docker inspection verified the actual ROS container has null ENTRYPOINT and CMD `sleep infinity`, policy no, state exited. Explicit sourcing is needed for future noninteractive ROS processes. | The configured container start launches sleep only, with no default ROS nodes. External launchers/installed services remain UNVERIFIED; no live ROS discovery was performed. Container running is insufficient; shared container shutdown stays external. |
| Agent: [main](../../../ros2_ws/src/robot_agent/robot_agent/agent_node.py), [registration](../../../ros2_ws/src/robot_agent/setup.py) | `ros2 run robot_agent robot_agent_node`; Humble/system Python 3.10, ament, TF, Nav2/action/std messages, sensor_msgs, cv_bridge/OpenCV, YAML, valid installed World Model. Continuous. | VERIFIED implementation; installed dependency closure/idle evidence UNVERIFIED. Manifest omits some imported camera/OpenCV dependencies. Own child before signaling; close waits for worker. |
| Gateway: [launcher](../../../ops/container/gateway-entrypoint.sh), [node](../../../ros2_ws/src/robot_gateway/robot_gateway/node.py) | Image default is launcher `--help`. Explicit launcher `--run --config ABS --state-mount ABS --media-mount ABS` invokes the private venv/overlay console script. Continuous, separate container. | BLOCKED pending identity/storage/DDS/resource review. Starts Store/worker/subscription even when features disabled. Owner drains/closes Gateway after Agent results. |
| RRC: [launch](../../../ros2_ws/src/driver/ros_robot_controller/launch/ros_robot_controller.launch.py), [driver](../../../ros2_ws/src/driver/ros_robot_controller/ros_robot_controller/ros_robot_controller_node.py), [SDK](../../../ros2_ws/src/driver/ros_robot_controller/ros_robot_controller/ros_robot_controller_sdk.py) | `ros2 launch ros_robot_controller ros_robot_controller.launch.py`; pyserial/messages/SDK, `RRC_DEVICE` defaults `/dev/rrc`, 1,000,000 baud. Continuous board telemetry. | **BLOCKED:** constructor opens serial, writes configured servo offsets and sends motor-zero. The additional demo requirement preserves safe zero/independent stop; unsolicited servo setup and motion-authority fencing still need review. No hardware write is executed by SB-01. Fresh telemetry/init service is insufficient to prove motion inhibit or emergency stop. |
| LiDAR: [selector](../../../ros2_ws/src/peripherals/launch/lidar.launch.py) | `ros2 launch peripherals lidar.launch.py`; `need_compile`, `LIDAR_TYPE`, actual matching driver, serial access. A1 selects sllidar node at `/dev/lidar`, 115200. G4/LD19 branches exist; [MS200 include](../../../ros2_ws/src/peripherals/launch/include/ms200_scan.launch.py) selects oradar_scan at `/dev/ldlidar`, 230400. LD14P explicitly unsupported. Continuous. | UNVERIFIED hardware selection/install. Require fresh LaserScan/frame/rate on actual scan topic; aliases differ by branch. Single owner closes serial; never launch twice with navigation base. |
| Odometry/TF: [controller](../../../ros2_ws/src/driver/controller/launch/controller.launch.py), [odom composition](../../../ros2_ws/src/driver/controller/launch/odom_publisher.launch.py), [rf2o](../../../ros2_ws/src/driver/controller/launch/rf2o_laser_odometry.launch.py), [EKF](../../../ros2_ws/src/driver/controller/config/ekf.yaml) | `ros2 launch controller controller.launch.py` composes RRC, robot description/joint state, odom publisher, IMU calibration/filter and EKF. `MACHINE_TYPE`/`need_compile` required. LiDAR branch also needs rf2o (`/scan_raw -> /odom_rf2o`). EKF consumes rf2o and IMU, publishes TF. | BLOCKED by RRC side effects and missing motion fence; TF/estimator validity UNVERIFIED. Require fresh unique odom->base/static TF, valid calibration and sensor inputs. Odom's Twist callbacks publish motor/servo commands; it is not a passive odometer. Own composed graph once. |
| Localization/maps: [localization](../../../ros2_ws/src/navigation/launch/include/localization.launch.py), [map YAML](../../../ros2_ws/src/slam/maps/map_classroom_2.yaml), [World Model](../../../ros2_ws/src/robot_agent/config/world_model.json) | Loads map_server, AMCL and localization lifecycle manager into nav2_container. Needs map image, params, scan, odom/TF. Continuous. | UNVERIFIED explicit map choice/hash/pose quality. Navigation defaults map_01; World Model says map_classroom_2. Require active lifecycle and fresh map->odom. No pose reset or map switching as cleanup. |
| Nav2: [top level](../../../ros2_ws/src/navigation/launch/navigation.launch.py), [base composition](../../../ros2_ws/src/slam/launch/include/robot.launch.py), [Nav2 nodes](../../../ros2_ws/src/navigation/launch/include/navigation_base.launch.py) | `ros2 launch navigation navigation.launch.py` consumes `need_compile`, `HOST`, `MASTER`, map/robot args, and already composes controller/LiDAR/rf2o. Loads controller/smoother/planner/behavior/BT/waypoint/velocity-smoother and lifecycle manager. Continuous. | BLOCKED by base/motion/map gates. autostart=true and 10 s delay do not prove readiness or prohibit motion. Require actual lifecycle/action/TF/costmap evidence with all motion ingress fenced. Do not compose a second base. |
| Aurora930: [launch](../../../deptrum_ws/src/deptrum-ros-driver/launch_aurora930/launch/aurora930_launch.py), [package](../../../deptrum_ws/src/deptrum-ros-driver/package.xml) | `ros2 launch deptrum-ros-driver-aurora930 aurora930_launch.py`; sourced deptrum overlay, ARM64 vendor SDK/OpenCV/USB. Continuous RGB source. | UNVERIFIED deployment/frame freshness. Namespace aurora, expected `/aurora/rgb/image_raw`; defaults also enable IR/depth/pointcloud. Budget streams explicitly. Generic peripherals depth-camera selector is not Aurora. Stop consumers then owned driver. |
| Snapshot/video/stream: [camera adapter](../../../ros2_ws/src/robot_agent/robot_agent/adapters/ros_camera.py), [MJPEG](../../../ros2_ws/src/robot_agent/robot_agent/adapters/mjpeg_stream.py) | Existing Agent EXECUTE_ACTION handlers call adapter snapshot, record_video or start_stream. **On demand**, no separate camera media launch. OpenCV codecs/media directory; streaming requires `HSMIBOT_STREAM_HOST` tailnet IPv4 and optional port, default 8081. | VERIFIED implementation; live codec/storage/stream acceptance UNVERIFIED. Startup must not capture or open listener. `/health` is not fresh-frame evidence. Agent closes adapter/listener; video/encoding competes with inference. |
| Arduino/environment: [firmware](../../../firmware/arduino_sensor_bridge/arduino_sensor_bridge.ino), [adapter](../../../ros2_ws/src/robot_agent/robot_agent/adapters/serial_environment.py) | Existing SENSE_AND_DETECT handler opens `/dev/arduino` at 115200 on first sample. Firmware continuously produces JSON telemetry: MQ2 A0, MQ135 A1, DHT22 pin 28. No separate ROS serial daemon in this path. | VERIFIED implementation; wiring/firmware/calibration/freshness UNVERIFIED. Require actual uptime and valid sensor fields; DHT values can be null. Agent owns serial close; competing clients/reset behavior need review. |
| WonderEcho/voice: [I2C](../../../ros2_ws/src/robot_agent/robot_agent/adapters/wonderecho_i2c.py), [voice](../../../ros2_ws/src/robot_agent/robot_agent/adapters/voice_command.py), [TTS](../../../ros2_ws/src/robot_agent/robot_agent/adapters/espeak_dynamic_tts.py) | Agent communication/audio adapters; on-demand bus transactions via smbus2 (bus 1/address 0x34 defaults). Dynamic speech separately needs espeak-ng/aplay/ALSA. No new voice daemon needed. | VERIFIED implementation; hardware recognition/playback UNVERIFIED. Neither listening nor playback is a startup probe. Agent owns waiters/resources; I2C access must be exclusive. |
| Person/face/recognition: [worker](../../../ros2_ws/vision/scripts/vision_worker.py), [recognition server](../../../ros2_ws/vision/scripts/infer_recognition_server.py) | `/usr/bin/python3 /home/ubuntu/ros2_ws/vision/scripts/vision_worker.py` uses ROS imports and a persistent AI-venv child. Person inference is started by this worker; face/recognition default fps=0. Models/ONNX Runtime/NCNN/gallery are deployment assets. | Face Recognition is **conditional UNVERIFIED**, not silently omitted or activated. Explicit selection/fingerprints/gallery acceptance and fresh results required. Enabling recognition also incurs person inference cost. Worker owns/terminates its children; no AI required for MINIMAL. |
| Backend: [bridge](../../../ros2_ws/src/robot_gateway/robot_gateway/ros_bridge.py), [contract](realtime-gateway-contract.md), [handover](integration-handover.md) | Authenticated WSS and durable ACK/resume; Gateway publishes existing StepRequest and forwards StepResult. No production server/credential provisioned here. | UNVERIFIED / command arming BLOCKED. All five flags remain false. Backend owns NOTIFY/LOG_EVENT/PUSH_ALERT. Close admission before drain; disconnect does not cancel an Agent step. |

The complete per-profile machine-readable matrix is maintained in
[bringup.py](../../../ops/robot_ops/bringup.py); its descriptive catalog is not
imported from runtime packages and contains no executor or shell commands.

Do not use [start_hsmibot.sh](../../../start_hsmibot.sh) for this workflow: it
starts/execs into Docker and writes device aliases. Broad
[bringup.launch.py](../../../ros2_ws/src/bringup/launch/bringup.launch.py) includes
controller, generic camera, LiDAR, apps, joystick, init-pose, startup-check and
web services. It is unsuitable for MINIMAL and not a verified safe FULL recipe.
The tracked legacy service specifies Restart=always; source presence does not
prove installation/current activity. Actual host boot hooks and externally
launched ROS nodes remain UNVERIFIED. The inspected container command is sleep,
which launches no ROS nodes itself. No service or ROS graph probe was performed.

## Readiness definitions and current blockers

| State | Required evidence |
|---|---|
| IMAGE_READY | Fresh image platform/tag metadata only; provenance/enrollment separate. |
| PROCESS_RUNNING | Exact process observation only; no ownership or readiness inference. |
| COMPONENT_READY | Fresh component-specific health/data/config evidence after approved probes. Not emitted by SB-01. |
| GATEWAY_READY | Owned singleton in the separate container, correct imports/config/storage, healthy worker/subscriptions. Does not imply Backend. Not emitted by SB-01. |
| BACKEND_COMMAND_READY | Valid owned Agent/Gateway path, authenticated/resumed Backend session, correlated approved safe E2E and no unresolved command-safety blockers. Never claimed by SB-01. |
| FULL_READY | Every required configured FULL component, including on-demand prerequisites, passes its agreed probes and safety gates; conditional deployment selection resolved. No fallback. |
| MINIMAL_READY | Only the six-entry MINIMAL dependency graph plus non-motion safety/Backend gates passes. Never implies Nav2/camera/AI/sensor readiness. |
| BLOCKED / UNVERIFIED | An observed failure or policy prohibition / absent, stale or insufficient evidence, respectively. Unknown remains unknown within each component. |

SB-01 has no component readiness probe implementation; source/process observations
never promote components to ready. Both profile readiness booleans remain false.
FULL additionally has a concrete RRC actuator-write blocker and unverified map,
TF/navigation, camera, optional AI selection, sensor and voice deployment.
MINIMAL omits those live subsystems but still needs the actual Agent import/World
Model closure, separate Gateway, DDS, persistence, resources, exclusive transport,
Backend authentication and a safe command-admission boundary.

Supporting prior evidence, not a fresh SB-01 runtime test: ROBO-OPS-03B-00 on
2026-10-19 observed ROS stopped with exit 255/restarts 0/policy no, another stopped
`hsmibot-ros` with policy unless-stopped, no Gateway container and a delivered
Linux/ARM64 Gateway image. Passive smoke correctly returned BLOCKED/2. The local
Gateway `.Id` was `sha256:78e30d9e5155fefd30c0a6d111b4c4764f282cdb55653fcea7eee7a08a8b4e31`;
02E's exported config digest is a different object. Local association does not
prove manifest/config/archive provenance or grant authority. Full identifiers and
delivery qualifications are retained in the [operations runbook](robot-ops-runbook.md).
The temporary 03B-00 report was supporting evidence only; no file under /tmp is a
runtime dependency. Preserve the legacy container without adopting/modifying it.

## SB-02 prerequisites, still separate approval gates

1. Enroll exact container/image identities and creator-owned Agent/Gateway
   processes. Resolve the legacy conflict and prior exit evidence under a reviewed
   policy without implicitly modifying/adopting the legacy container. Architecture
   approval does not enroll a process or authorize activation.
2. Verify actual ROS container startup command/hooks, installed service activity,
   import/World Model closure, graph ownership, exact domain/RMW/interfaces,
   discovery and all authorized publishers. A domain ID is not authentication.
3. Approve Gateway state/media/config mounts, UID/modes, filesystem support,
   backups, first initialization/migrations and compatible restore. Gateway can
   mutate journals before worker locking. Do not use its queue CLI as a passive
   DB probe; even status may initialize state.
4. Measure per-profile CPU/PID/RAM/USB/encoding/inference feasibility. Prior host
   evidence shows memory cgroups disabled and Docker MemoryLimit/SwapLimit=false.
   CPU/PID limits or monitoring do not enforce RAM. Obtain separate maintenance
   approval for remediation/reboot or an explicit bounded risk exception.
5. Agree measurable component probes and deadlines. PROPOSED initial startup
   deadline 30 s/component, safe WAIT E2E observation 15 s, shutdown drain 15 s;
   these are unvalidated design values. Timeout must report BLOCKED/unknown
   cleanup, with no force-kill, automatic retry, adoption, deletion or recreation.
6. Establish reviewed Backend-only new-motion authority. For FULL, review RRC
   servo initialization and every alternate velocity/servo/goal producer,
   including keyboard/joystick, app/legacy nodes, Nav2 and remote DDS participants.
   Startup must initiate no movement or new goal. Preserve independently available
   emergency stop and safe motor-zero; neither grants permission to resume motion.
   Only validated authorized Backend workflows through Gateway/Agent may initiate
   new tasks. Validate stale-command rejection, cancellation termination and bounded
   safe behavior after connectivity loss; current disconnect does not stop an active
   Agent task. Existing firmware/drivers do not establish these guarantees. See the
   [demo acceptance gate](backend-driven-demo-acceptance.md). Resolve map identity,
   unknown/gray occupancy and boundary limits in [navigation limitations](navigation-map-limitations.md).
7. Approve a synthetic staging Backend endpoint/auth/TLS/token/session-fencing
   and ACK/idempotency/reconciliation plan. A future MINIMAL test needs explicitly
   approved realtime/commands activation; upload/map/catalog flags can stay false.
   SB-01 does not change flags or send any request.
8. Authorize the exact future live scope and operator procedure separately. Gate
   MINIMAL first; FULL hardware/Nav2/camera/voice/AI acceptance needs additional
   explicit review. Never treat a successful offline plan as live permission.

## First proposed non-motion Backend E2E and recovery

After those approvals, use one fresh workflow/step pair with the frozen request
payload (illustrative data only; no sender is implemented/executed by SB-01):

```json
{"workflow_id":"sb02-nonmotion-unique","step_id":"wait-unique","type":"CONDITION","action":"WAIT","params":{"duration_seconds":1,"reason":"USER_INSPECTION"}}
```

Verify authenticated session/resume, durable command decision, exactly correlated
Agent result and Backend durable result ACK using the actual frozen envelope.
Expected Agent output identifies WAIT/duration/reason; verify workflow/step and
transport correlation separately. A transport ACK alone is not execution. No
camera, voice, serial, navigation goal, motor or servo operation is needed.
The production Agent accepts other step types too: an approved exclusive staging
publisher/allowlist and DDS isolation are essential. Do not replay an uncertain
command or restart Agent to clear dedup state. No production E2E is established here.

Future shutdown must close Backend admission, establish terminal/idle execution
evidence, drain owned Agent work while Gateway remains available, then drain
Gateway and stop only owned component processes in reverse dependency order.
Shared ROS container and external processes are outside implicit shutdown rights.
Cancel success is not termination; WAIT and several other actions are not
cancellable, and Agent worker/Gateway joins lack hard bounds. If ownership, idle
state or cleanup is unknown, report BLOCKED and require reviewed manual recovery.
Preserve DB/WAL, media, ACK cursors and DELIVERY_UNCERTAIN evidence. Never erase
state, restart blindly, stop the shared container or signal observed PIDs as repair.
Today `robot-down` only refuses live shutdown; it performs none of these steps.

## Offline validation and scope

Use the existing stdlib runner (no pytest installation):

```bash
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=ops python3 -B -m unittest discover -s ops/tests -p 'test_*.py' -v
bash -n ops/container/gateway-entrypoint.sh ops/container/gateway-build.sh
git diff --check
```

The three new wrappers are Python, so validate them with Python 3.10 `ast.parse`,
not bash syntax. Tests use injected Docker/proc evidence and isolated temporary
fixtures; no real runtime or hardware is exercised. SB-01 retains all original
208 regression methods and adds focused graph, readiness, conflict, timeout,
privacy and no-activation tests. No runtime imports, database initializers,
network probes, device opens, new dependency install or boot/config changes are
part of this patch. No raw logs, credentials, runtime state or model/gallery data
are committed. The unrelated untracked `tructure"` remains outside the scope.

SB-01 verification on 2026-10-19: **240 unittest methods passed, 0 failures,
0 errors, 0 skips** (all original 208 plus 32 new), in 2.123 s on host Python.
All six changed/new Python entrypoint/module/test files passed Python 3.10
grammar parsing; actual Python 3.10 runtime execution remains unverified.
Existing Gateway/host shell scripts passed `bash -n`. Direct up FULL/MINIMAL
and down smoke checks returned valid JSON/exit 2 without inspection; status help
returned 0 without inspection. Status execution tests used injected/fake Docker
only. Documentation links and Git whitespace checks passed. The sole live
SB-01 Docker query was selected read-only ROS startup metadata inspection.

NO_RUNTIME_ACTIVATION / NO_CONTAINER_MUTATION / NO_HARDWARE_ACTIVATION /
NO_BACKEND_PRODUCTION_E2E.
