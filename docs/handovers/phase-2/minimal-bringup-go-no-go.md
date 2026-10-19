# SB-02A-FINAL: first controlled MINIMAL bringup

**SB-02B-PREP update (2026-10-20):** the opt-in
`robot_agent_wait_only_test_node` source entrypoint is now implemented. It uses
the shared real Agent request/result pipeline, admits only integer one-second
CONDITION/WAIT and imports/constructs no optional adapters. The standard Agent
and its unbounded normal WAIT behavior remain unchanged. Source implementation
removes that code-design blocker; installed identity/DDS isolation, staging
Gateway, storage/resources and owned rollback still make live MINIMAL **NO-GO**.
See [implemented mechanism, preflight checks and staging proposal](isolated-minimal-prep.md).
The SB-02A trace below records the earlier standard-Agent baseline; its proposed
WAIT-only fix is superseded by this explicit test entrypoint, not by a new default.

Source assessment from starting HEAD `e20f80e`, 2026-10-20.
**NO-GO for live `robot-up --minimal`; separately NO-GO for Backend E2E.**
GO only for the offline dependency plan/tests. Authorization alone cannot make
today's stub start anything: it always returns BLOCKED/2 without runtime actions.
No live executor is added by this assessment.

The [FULL motion audit](backend-driven-demo-acceptance.md) is not repeated here.
FULL motion-authority, physical cancellation, E-stop and active-motion loss
acceptance are **not prerequisites for a genuinely isolated WAIT-only trial**.
Isolation has not been proved or implemented. MINIMAL requires its own blocking
isolation gate; this is not permission to operate hardware.

## Source-backed graph and initialization

HOST owner/preflight -> existing ROS container (sleep only) -> sourced ROS/Agent
library/World Model closure. In parallel: approved Gateway image + persistent
trial mounts + compatible DDS -> separate Gateway. Gateway result subscription
before isolated Agent -> request/result graph -> separately authorized staging
Backend E2E. No Nav2 server, RRC, localization, LiDAR, TF producer, camera/AI
worker, voice poller or sensor daemon is needed for a one-second WAIT.
Backend-disabled local smoke is not MINIMAL_READY; Backend evidence remains a
required part of that readiness definition.

| Context / real source | Trace and proof boundary |
|---|---|
| **HOST**: [wrapper](../../../scripts/robot-up), [CLI/catalog](../../../ops/robot_ops/bringup.py) | up/minimal describes prerequisites only; no Docker query/start. Status uses 03A, which cannot inspect the separate Gateway, attest DDS or enroll owners. Later reviewed owner/stop and passive readiness support are needed. |
| **ROS DOCKER**: [recipe](../../../docker/Dockerfile), prior metadata in [SB-01](simple-bringup-runbook.md) | Actual last-inspected CMD is sleep infinity, null ENTRYPOINT. Starting the container starts sleep, not ROS nodes/Agent. This task makes no fresh Docker-state claim. Explicit noninteractive sourcing is needed; do not rely on .bashrc or broad bringup. |
| **ROS DOCKER**: [console registration](../../../ros2_ws/src/robot_agent/setup.py), [Agent main/constructor](../../../ros2_ws/src/robot_agent/robot_agent/agent_node.py) | main initializes rclpy, constructs Agent, then spins. Libraries include ROS/ament/TF, nav2_msgs/action_msgs, sensor_msgs/cv_bridge/OpenCV and YAML. Optional WonderEcho imports smbus2 under a guarded try. Libraries are not live servers. Installed Python/overlay/import hooks and native modules remain UNVERIFIED. |
| **ROS DOCKER**: [Nav2 adapter](../../../ros2_ws/src/robot_agent/robot_agent/adapters/nav2_navigation.py) | Constructor creates a client node, SpeedLimit publisher, executor and thread; it creates no Nav2 server and sends no goal or speed-limit publication. Goal submission is inside move_to_point, reached by a navigation request, not initialization. |
| **ROS DOCKER**: [camera](../../../ros2_ws/src/robot_agent/robot_agent/adapters/ros_camera.py), [serial](../../../ros2_ws/src/robot_agent/robot_agent/adapters/serial_environment.py), [I2C](../../../ros2_ws/src/robot_agent/robot_agent/adapters/wonderecho_i2c.py), [voice](../../../ros2_ws/src/robot_agent/robot_agent/adapters/voice_command.py), [TTS](../../../ros2_ws/src/robot_agent/robot_agent/adapters/espeak_dynamic_tts.py) | Camera/result/text adapters create subscriptions/locks, not camera capture or MJPEG listeners. Serial constructor sets serial=None; connection opens only on sampling. I2C constructor stores bus factory; SMBus opens only on operation. Voice/audio constructors do not poll/play. Agent constructs no RRC/Board or physical controller driver and issues no actuator command during these reviewed constructors. |
| **ROS DOCKER**: [World Model](../../../ros2_ws/src/robot_agent/robot_agent/world_model/loader.py), [WAIT](../../../ros2_ws/src/robot_agent/robot_agent/steps/condition.py) | Loads installed world_model.json into memory, with no DB/map activation. Missing TF is caught by the zone timer; no TF producer is needed for WAIT. CONDITION/WAIT sleeps then returns StepResult, without hardware/controller/ROS calls. It rejects nonpositive/non-integer duration but has **no upper bound**. WAIT is not cancellable. |
| **GATEWAY DOCKER**: [image](../../../docker/robot-gateway.Dockerfile), [launcher](../../../ops/container/gateway-entrypoint.sh) | UID 1000, separate private venv/overlay. Default --help does not start. --verify-image checks imports; --verify also validates config/mount metadata, without Store construction. --run executes private Python/console script using sealed validated config. None was executed here. |
| **GATEWAY DOCKER**: [node](../../../ros2_ws/src/robot_gateway/robot_gateway/node.py), [Store](../../../ros2_ws/src/robot_gateway/robot_gateway/store.py), [worker](../../../ros2_ws/src/robot_gateway/robot_gateway/worker.py) | Construction creates/opens queue.sqlite3, WAL/schema and possible migrations, then worker.lock/recovery and result subscription. Store writes precede worker locking. Disabled flags do not prevent writes. RealtimeStore opens when realtime is enabled; MapStore only with its extension. |
| **GATEWAY / Backend**: launcher, [WSS](../../../ros2_ws/src/robot_gateway/robot_gateway/realtime_transport.py), [session](../../../ros2_ws/src/robot_gateway/robot_gateway/realtime_session.py) | **Approved launcher requires all five flags false and endpoint/token/CA fields empty.** A sealed config prevents replacing it to arm WSS/commands. Thus no Backend connection/request bridge through this launcher. A staging-capable launcher/image must be reviewed separately; direct Python/config bypass is not remediation. |

**Conclusion:** reviewed source supports non-actuating initialization and WAIT
without physical controller construction, Nav2 servers or actuator commands.
It is not adapter-free: Nav2 and hardware-related adapter objects are always
constructed. This is source proof and mocked logic evidence, not actual installed
imports/constructor execution or isolation proof.

The standard Agent still registers hardware-capable NAVIGATE/EXECUTE_ACTION and
sensor/voice handlers on its request topic. Promising to send only WAIT does not
enforce isolation, especially in the privileged shared ROS container.
Smallest targeted future fix: a reviewed explicit WAIT-only admission mode,
selected **before optional adapter construction**, registering only CONDITION/
WAIT and rejecting other actions before submission. Admit exactly integer
duration 1 and reason USER_INSPECTION; omit navigation/camera/serial/I2C/audio
adapters. Preserve frozen request/result payloads and normal behavior outside
that explicit mode. This is a **plan**, not an implemented flag or entrypoint.
Attest approved installed dependencies, test DDS peers and absence of actuator
receivers. FULL motion implementation is not needed to prove this smaller boundary.

## Concrete gates and smallest remediation

| Gate | VERIFIED / UNVERIFIED / BLOCKED and evidence | Smallest remaining action |
|---|---|---|
| ROS/Agent ownership and CLI | **BLOCKED**: up/down stubs; no enrolled owner or child termination facility. | Separate reviewed manual-session executor/stop implementation. Bind local daemon, boot ID, full container/image ID and creator-owned child identity. Killing Docker exec CLI or signaling a scanned PID is not ownership/cleanup. |
| Legacy conflict | **BLOCKED**: prior extra stopped hsmibot-ros/unless-stopped; 03A blocks all additional containers. | Approve exact-ID dormant legacy exclusion and prove no interference in test participant set; abort on drift/activity. Do not remove, modify, adopt or stop legacy. Explicitly enroll separate Gateway; never suppress arbitrary extra containers. |
| Gateway identity | Prior local Linux/ARM64 tag/ID association **VERIFIED**; current mapping **UNVERIFIED**, no enrolled container **BLOCKED**. | Reinspect immutable artifact/critical config/layers, approve concrete container manifest/ID. Config/index/manifest IDs are distinct. No pull/build/load fallback. |
| Storage/init/migration | **UNVERIFIED**; startup **BLOCKED** pending DB write rights. Canonical disjoint mounts, supported filesystem and UID/modes required. | Approve exact trial mounts, capacity, init/migration/backup/restore. Proposal: dedicated persistent trial storage, not production journals. Preserve trial identity/stream; new test storage is not replacing production state for recovery. |
| DDS/network | **UNVERIFIED**: domain/RMW/interfaces/peers unattested. Launcher accepts no arbitrary ROS args. | Approve actual domain ID, compatible RMW/config, discovery/host-network/private-IPC/SHM behavior and authorized peers. No domain/RMW value is silently chosen. Domain/namespace alone is not authentication. |
| Resources | **UNVERIFIED** for this small graph; prior memory-cgroup disablement means no hard RAM boundary. | Measure bounded trial headroom/CPU/PIDs, one one-second step, queues/logs; approve budgets and an explicit short non-motion risk decision if RAM cannot be capped. No FULL AI/Nav2 capacity approval needed; no CPU-as-memory-limit claim. |
| Timeouts/rollback | **BLOCKED**: no owned executor; Agent/Gateway joins lack hard bounds; constructor failure cleanup incomplete on some paths. | Approve readiness/stop probes and exact-identity escalation. Preserve state, do not retry/restart/recreate/delete. A shell timeout cannot establish container-side child exit. |
| No unsolicited hardware commands | Reviewed source initialization/WAIT **VERIFIED**; installed closure **UNVERIFIED**. | Verify installed source/import identity and clean environment; do not start RRC/Nav2/camera/sensors/voice/bringup. No hardware controller or actuator write is needed. |
| MINIMAL isolation | **BLOCKED**: Agent not WAIT-only and WAIT duration uncapped. | Implement/review narrow mode and rejection-before-adapter/worker tests; prove participant/actuator isolation. FULL motion approval is not a substitute. |
| Launcher Backend capability | **BLOCKED**: all-disabled-only launcher rejects Backend config. | Separately reviewed staging-capable launcher/image and narrow admission. Preserve default guards, sealing/storage validation and production defaults. No direct-start bypass or artifact build/import here. |
| Backend auth/ACK/test permission | Evidence **UNVERIFIED**, E2E authorization **BLOCKED**. | Approve staging WSS URL, robot hsmibot, TLS/CA, scoped private token/rotation/expiry, clock bounds, sole-session fencing and durable ACK/resume/idempotency. Only after launcher change may explicitly approved realtime/commands be armed; upload/map/catalog remain false. |

Historical artifact: `gfa26se22-hsmibot-gateway:mac-m4pro-local-base-01`, daemon
ID `sha256:78e30d9e5155fefd30c0a6d111b4c4764f282cdb55653fcea7eee7a08a8b4e31`.
It is not newly inspected or proven staging-capable by this task.
Launcher findings describe the repository's approved launch contract; exact
in-image source association still needs attestation. An unverified differing
launcher is not an authorized replacement.

## Exact contexts and commands — review only, DO NOT RUN this sequence

No approved complete HOST activation command exists today. Docker-side source
entrypoints below are exact, but deployment values/manifest and child ownership
are unresolved. Do not invent a Gateway create recipe, DDS value or new Agent
flag to pretend the procedure is ready. Materialize/review those before approval.

| Context | Command / interpretation |
|---|---|
| HOST, safe today | `./scripts/robot-up --minimal --json`: plan, exit 2. `./scripts/robot-status --minimal --json`: passive, exit 2. `./scripts/robot-down --minimal --json`: refuses shutdown, exit 2. |
| HOST, future readonly preflight | `docker --host unix:///var/run/docker.sock ps -a --no-trunc`; selected container/image inspect queries from passive supervisor. Record full IDs, state, StartedAt/FinishedAt/RestartCount before/after. Review a separate-Gateway passive collector; no environment/secret dump. |
| HOST, future start transport only | `docker --host unix:///var/run/docker.sock start "$ROS_ID"`, with ROS_ID the freshly verified/enrolled full ID of gfa26se22-hsmibot-ros. Explicit mutation requiring approval; starts sleep only. Not implemented by robot-up. |
| ROS DOCKER, existing normal Agent argv | Clean noninteractive `/bin/bash --noprofile --norc`: `source /opt/ros/humble/setup.bash`, `source /home/ubuntu/ros2_ws/install/setup.bash`, then `exec ros2 run robot_agent robot_agent_node`. Verify installed console script/system Python 3.10 and source. This normal hardware-capable Agent command is **not approved for isolated trial** until narrow admission/constructor behavior is implemented/reviewed. |
| HOST -> ROS DOCKER mapping | Future owned executor invokes that entrypoint as ubuntu inside enrolled ROS container. `docker --host unix:///var/run/docker.sock exec --user ubuntu "$ROS_ID" /bin/bash --noprofile --norc ...` is transport only, not a child ownership/cleanup design. No nonexistent helper is presented as available. |
| GATEWAY DOCKER, verification | `/opt/robot-gateway/gateway-entrypoint.sh --verify-image`; or `/opt/robot-gateway/gateway-entrypoint.sh --verify --config /etc/robot-ops/gateway.yaml --state-mount /home/ubuntu/share/robot_gateway/state --media-mount /home/ubuntu/ros2_ws/media`. Requires authorized container execution/mounted inputs even though it does not construct Store. Not run here. |
| GATEWAY DOCKER, disabled runtime argv | `/opt/robot-gateway/gateway-entrypoint.sh --run --config /etc/robot-ops/gateway.yaml --state-mount /home/ubuntu/share/robot_gateway/state --media-mount /home/ubuntu/ros2_ws/media`. Writes DB/schema/recovery; supports no Backend E2E under current guard. Image ENTRYPOINT is launcher; CMD --help alone does not start. |
| GATEWAY DOCKER, launcher-selected Python trace | `/opt/robot-gateway/venv/bin/python /opt/robot-gateway/install/robot_gateway/lib/robot_gateway/robot_gateway_node --config /proc/self/fd/<sealed-fd>`. fd created by launcher; **not a direct-start alternative**. Launcher sources Humble/private overlay. |

Future explicit environment: approved PATH/HOME/locale, PYTHONDONTWRITEBYTECODE=1,
no inherited PYTHONHOME/PYTHONPATH/BASH_ENV or arbitrary startup hooks before
sourcing; record actual ROS_DOMAIN_ID, RMW_IMPLEMENTATION, ROS_LOCALHOST_ONLY and
middleware config path. ROS-generated PYTHONPATH after sourcing is expected.
Values/configuration must agree across containers. Launcher clears Python
overrides but does not attest DDS. None is set/changed here.

PROPOSED mount manifest, not provisioned: host
`/var/lib/robot-ops/hsmibot/sb02a/state` -> Gateway
`/home/ubuntu/share/robot_gateway/state` RW; host
`/var/lib/robot-ops/hsmibot/sb02a/media` -> Gateway
`/home/ubuntu/ros2_ws/media` RO; approved disabled config ->
`/etc/robot-ops/gateway.yaml` RO. State UID/GID 1000/mode 0700; media same UID,
not group/world writable; ext4/xfs/btrfs, no symlink/overlapping/nested mounts.
Launcher mount arguments equal those exact mounted roots. Gateway gets no
device/Docker socket/broad workspace/share mount. Later staging credentials need
separate approved private RO mount. These paths/topology require approval; no
directory/DB was created. Producer-media path remains consistent for future events.

## Future operator-reviewed sequence and checkpoints

All times are **PROPOSED budgets**, not kernel/ROS hard guarantees. No step was
executed; later executor review must show how deadlines/child exit are observed.

| Step / checkpoint | Action and expected observation | Budget / failure |
|---|---|---|
| 0. Offline release | Implement/review missing isolated admission, staging launcher, owner/stop and passive DDS/Gateway readiness support; rerun regression. | Current NO-GO stops live work here; implementation authorization is distinct from activation. |
| 1. HOST safe preflight | Readonly inventory/source/import/deployment identities, dormant legacy exclusion, approved mounts/config/backups, resource headroom and test participant isolation. Record initial stopped/sleep state. Never construct Store or queue CLI as a DB probe. | 10 s/query, 60 s overall; failed/unknown evidence aborts without mutation. |
| **A. Explicit operator authorization** | Approve exact IDs/manifest, installed closure, WAIT-only mode/isolation, trial DB initialization/migration rights, budgets, creator-owned process stop and rollback. Authorize only ROS sleep and required trial processes. | No dependent action without approval; no FULL motion permission needed/requested. Backend requests still forbidden. |
| 2. HOST/DOCKER prerequisites | Owner starts enrolled ROS if needed, confirms sleep-only graph; creates/starts only approved separate Gateway, validates imports/config/mounts before disabled --run. | ROS 10 s, each verification 15 s, Gateway startup 30 s. Failure means no next start or fallback. No deletion/recreation. |
| 3. Agent and DDS | After Gateway result subscription, owner starts only reviewed narrow Agent. Observe actual process/node identities, request/result subscriptions, compatible QoS/domain/RMW/peers and no actuator receivers/task writers. | Agent 30 s, DDS evidence 15 s; no request yet. No launch/controller/goal/velocity as probe. |
| 4. Local smoke | Observe Gateway healthy worker and Agent/DDS graph. Gateway health timer is 30 s, so first health observation may need up to 35 s. Record identity/config/DDS evidence. | 120 s total smoke; absent evidence is not ready. Backend disabled; not MINIMAL_READY or Backend-ready. |
| **B. Separate Backend E2E authorization** | After staging-capable artifact is reviewed and isolation holds, approve endpoint/TLS/token/ACK/session plan, any owned Gateway replacement/restart, realtime DB initialization and exactly one correlated one-second WAIT. | Current launcher blocks this checkpoint. No implicit flag toggle, endpoint call or DB initialization. Upload/map/catalog false. |
| 5. Staging E2E | Authenticated hsmibot, negotiated subprotocol/TLS, unexpired token, session.resume/durable cursor, allow_new_steps and sole-session fencing. Send SB-01 CONDITION/WAIT duration 1/USER_INSPECTION. Correlate durable command decision, terminal Agent result and Backend commit-before-ACK/cursor. | 10 s each connect/handshake/resume; 15 s WAIT/result after dispatch; ACK 10 s; 60 s overall. ONLINE/ACK alone is not execution. Timeout preserves uncertainty, no reissue/restart. |
| 6. Stop/rollback | Close admission; allow known one-second noncancellable WAIT to finish and prove terminal/idle. Owner stops Agent child/session, keeps Gateway for result drain, then stops only enrolled Gateway. Prove no orphan. | Agent grace 15 s, Gateway drain/exit 15 s. Timeout -> CLEANUP_UNVERIFIED, block starts. Docker CLI exit is insufficient. Escalation needs preapproved exact-identity policy; no invented automatic force-kill. |
| 7. Evidence/preserve | Compare Docker before/after; retain trial DB/WAL/media/config/ACK identity and uncertainty. Never delete state/container or touch legacy. Shared ROS remains external unless exact restoration separately approved with no foreign child. | No automatic recovery. If cleanup unproved, leave blocked handover; do not claim completed rollback. |

Success proves neither production Backend E2E nor Nav2/motors/E-stop/camera/AI/
sensor/FULL readiness. It does not authorize resuming any prior physical workflow.

## Offline verification boundary

Tests inspect constructor AST/call paths, execute named pure WAIT definitions with
mock sleep, and reuse existing launcher validation fixtures/fake readers. No ROS/
Agent/Gateway node, DB initializer, device, Docker or Backend is executed.
The original 254 regression methods are retained. New checks cover scope of
MINIMAL gates, lazy adapters, Nav2-client-only construction, missing WAIT cap,
all-disabled launcher rejection and Store-before-worker ordering. Installed Python
3.10 imports, DDS, mount/schema/resource/stop bounds and Backend remain UNVERIFIED.

On 2026-10-20 the full stdlib suite passed **266 tests: all original 254 plus
12 new MINIMAL assessment tests**, with zero failures, errors or skips (2.311 s).
Python 3.10 grammar, shell syntax, document links and Git whitespace checks
passed. No runtime, Docker, database, hardware or Backend execution/query was
performed in this task; actual Python 3.10 execution remains unverified.

NO_RUNTIME_ACTIVATION / NO_CONTAINER_MUTATION / NO_HARDWARE_ACTIVATION /
NO_BACKEND_PRODUCTION_E2E.
