# FULL-01D: opt-in Robot navigation profile

> **Superseded in part (2026-11-01, simple dispatch):** the Backend no longer renews MOVE_TO_POINT every 50 ms
> and the Gateway no longer expires navigation 2 s after the last renewal. The Backend sends a Mission's Robot
> steps once in a `WORKFLOW` message (MQTT 5 expiry 1 s); the Gateway bounds navigation by `timeout_seconds`
> and keeps renewing only the local motor lease below. See `docs/contracts/mqtt-v2/robot-gateway-mqtt-v2.md`.

Robot-side implementation only. **No live NAVIGATE E2E has been verified.**
No containers, ROS nodes, drivers, Gateway, Backend or physical devices were
started by this change. Motor power remains disconnected. A separate explicit
approval is required before running any live commands below.

The C8 WAIT entrypoint, canonical v2 schema, examples, tests and evidence remain
in place. `python -m robot_mqtt_gateway` still accepts only WAIT. The separate
`python -m robot_mqtt_gateway.full_runtime` requires `profile: full_navigation`
and an explicitly enabled private configuration; the example is disabled.
FULL navigation no longer reads an expiring authority review file (the wait-only
C8/staging profile still does), so nothing here has to be renewed every 24 h.
The general `robot-up --execute` operations interface remains blocked; it does
not silently select this attended manual profile.

## Implemented path

```
Backend-owned MQTT COMMAND (durable IDs, QoS 1, TLS, retain false)
  -> FullEngine / existing Journal / existing authenticated MQTT transport
  -> Robot Agent NavigationExecution (one worker, same Gateway process)
  -> existing Nav2NavigationAdapter /full/navigate_to_pose
  -> controller_server + behavior_server /full/cmd_vel_nav
  -> velocity_smoother /full/cmd_vel_smoothed
  -> collision_monitor /full/cmd_vel_safe
  -> standalone minimal_motor_bridge -> MecanumChassis
  -> MotorsState /full/set_motor -> existing RRC ~/set_motor remapped
  -> four motors
```

The bridge publishes no odometry or TF. The source-based helpers launch no
legacy `odom_publisher`, EKF, RF2O, base graph or sensor bringup. Retain the one
existing RF2O + EKF `odom -> base_footprint` chain. No map registry or map asset
changes: `map_apartment_20261104` remains the default.

The Agent execution owner is deliberately in the Gateway process, with no ROS
step-request subscription. It uses the existing adapter, not the normal Agent's
optional hardware adapters. Journal locking, a FULL process lock and graph
checks reject competing owners. C8 and FULL must use **the same existing
persistent journal** for the same broker/topic namespace; do not create a fresh
journal or copy/reset its tombstones to switch profiles. Stop the previous
Gateway/Agent first. Cross-host ownership still requires the broker's exact ACL,
one credential holder and one Backend principal, as in C8.

## Motion gates and stop behavior

- Start DISARMED. No lease is published until a durable, admitted Backend command
  is running and the adapter owns an accepted Nav2 goal. No new command or
  arbitrary ROS step request can arm the bridge by itself.
- The Gateway renews a per-execution, sequenced monotonic lease every 50 ms,
  valid for at most 250 ms. The bridge rejects stale/replayed leases and retires
  completed execution tokens. Queue depth is one. Both processes run on this
  Pi's shared monotonic clock, including its retained container.
- The bridge accepts only Collision Monitor output on `/full/cmd_vel_safe` and
  independently times out safe commands after 250 ms. It also requires fresh
  `/scan_raw` data and fresh LiDAR/base/odom TF evidence; Humble Collision Monitor
  alone is not treated as fail-closed for stale or untransformable sources. It caps
  the **XY vector magnitude** at 0.2 m/s and angular Z at 0.5 rad/s. All six
  Twist values must be finite; unused Z/roll/pitch axes must be zero. Invalid
  commands stop and latch a fault. Chassis geometry uses the existing
  `MecanumChassis` defaults; physical calibration remains a live-test requirement.
- Lease loss, cancellation, errors, timeout and controlled shutdown revoke
  authority and publish zeros before best-effort action cancellation. An
  interrupted/faulted execution cannot resume when duplicates or connectivity
  return. Restart only after inspecting/canceling residual goals and restoring
  the controlled graph. Successful completion disarms and allows a new command.
- RRC has a separate monotonic watchdog thread, checked every 50 ms, with a
  350 ms timeout. It repeatedly sends all-four zero commands when stale, even
  if the ROS executor stalls or the bridge dies. Valid motor messages must
  contain exactly IDs 1..4 with finite RPS <=2 in magnitude; malformed or
  unauthorized messages send zero and do not refresh the watchdog. This
  watchdog is enabled in the driver by default, including legacy use.
- FULL starts RRC with `full_navigation_only:=true` and remaps the existing
  motor interface onto `/full/set_motor`. It admits only the bridge's sole
  publisher. The bridge and Gateway also check the expected publishers and
  subscriber. The serial SDK serializes frames and bounds serial writes at
  200 ms, so the watchdog cannot interleave a stop frame with another write.
- Default `/cmd_vel` publishers and default RViz navigation goals have no FULL
  actuator path. While disarmed even valid safe output produces only zero.
  Additional FULL velocity/motor writers, FULL action clients (including RViz),
  duplicate Gateway/Agent nodes or a stale/faulted bridge block admission.

Graph identities are **not DDS authentication**. This academic MVP requires a
controlled DDS domain with trusted participants and no additional motor/serial
writers; enforce SROS2 externally if untrusted participants must share it.

The watchdog cannot guarantee a stop if RRC/Python/OS hangs, a serial write/lock
hangs despite its timeout, USB/serial communication is lost, or firmware ignores
the stop. No firmware-side motor watchdog has been verified here. Timer bounds
assume normal scheduling; they are not hard real-time guarantees. **Software
watchdogs do not replace a physical emergency motor-power cutoff.**

## Required Backend integration (not implemented in this repository)

The supplied canonical MQTT v2 contract is **WAIT-only** and explicitly has no
NAVIGATE or cancellation shape. This Robot profile is an opt-in extension
proposal using the same v2 common envelope, topics, IDs, auth, receipt ACK,
failure result and RESULT_ACK. It must not be represented as an already agreed
or verified Backend contract. No Backend source or canonical WAIT schema was
changed. Required integration before enabling FULL:

1. Accept/produce only `stepType: "NAVIGATE", action: "MOVE_TO_POINT"` for this
   profile. `input` requires numeric `x`, `y`, `yaw`, and integral
   `timeout_seconds` in 1..120. Optional `frame_id` must be `map` and optional
   `max_speed` must be >0 and <=0.2 (default 0.2). XY must be within +/-1000 m
   and yaw within +/-pi; this is input bounding, not an assertion of map
   reachability. No endpoint IDs, patrols, docking or arbitrary extra fields.
   The COMMAND uses the existing Backend-owned positive int64 command/run/step
   IDs and absolute UTC `expiresAt`; allow timeout plus transit margin before
   that deadline. Invalid messages get no invented rejection ACK.
2. Re-publish the **identical** committed COMMAND at least every 500 ms during
   an authorized running step, even after COMMAND_ACK, and stop publishing on
   cancellation/authority loss/terminal state. Set MQTT 5
   **MessageExpiryInterval=1 on every original and repeated publication**;
   never store/replay these renewals with a longer original expiry. FULL
   rejects deliveries missing this property. The existing five-second WAIT
   retry cadence cannot authorize navigation. Verify broker expiry enforcement.
3. The Gateway expires Backend execution authority after two monotonic seconds
   without an accepted identical command. Locally queued MQTT events older
   than 250 ms fence the connection. This avoids interpreting old queued
   duplicates as current authority. With the agreed one-second original broker
   expiry, in-transit duplicates can still extend stopping after Backend death
   or cancellation: allow conservatively about four seconds through broker,
   local queue, Backend lease, bridge and RRC timeouts under normal scheduling.
   v1 had no immediate MQTT cancel message; v2 adds CANCEL. A future immediate
   remote cancel requires a separately agreed contract; do not claim it exists.
4. Persist `STEP_RESULT SUCCEEDED` with exactly
   `output: {"action":"MOVE_TO_POINT"}, error: null`. Failures (including
   cancellation/timeouts) reuse `FAILED, output: null, error: <bounded text>`.
   No invented CANCELED wire status. Retain existing relationship/expiry checks,
   database transactions, application RESULT_ACK and duplicate result handling.
   Verify the immutable IDs/fingerprint remain valid when switching from WAIT.
5. Complete the FULL authority review only after verifying the ACL, single
   Backend owner, canonical database/journal continuity, trusted DDS graph and
   all the renewal/expiry/cancellation semantics above. Review removal,
   invalidation or expiry revokes active authority. Do not just set flags true
   to bypass this blocker.

No Backend create/start endpoint for NAVIGATE is supplied by the current
contract. The Backend team must provide the approved create/start/cancel API
and fresh committed IDs. Do not fabricate IDs or use `mosquitto_pub`, RViz or a
ROS action CLI to substitute for an authorized Backend execution.

## Offline verification commands

Run from repository root. This host has system jsonschema/PyYAML and an existing
C7 environment containing pinned paho-mqtt 2.1.0; the extra path below supplies
that library only. No dependencies were fetched and no ROS runtime was used.

```bash
export PYTHONPATH="$PWD/ros2_ws/src/robot_mqtt_gateway:/home/hsmibot/.local/share/hsmibot-c7-venv/lib/python3.13/site-packages"
python3 -B -m unittest discover -s ros2_ws/src/robot_mqtt_gateway/test -v
PYTHONPATH=ops python3 -B -m unittest discover -s ops/tests -v
PYTHONPATH=ros2_ws/src/robot_agent python3 -B -m unittest discover -s ros2_ws/src/robot_agent/test -p test_isolated_wait_agent.py -v
bash -n ops/mqtt/full-navigation.sh
python3 -B -m robot_mqtt_gateway.full_runtime --config ops/mqtt/gateway.full.json.example --check-config
git diff --check
```

New tests inject authorization/graph/connection loss, stale Backend duplicates,
delayed MQTT delivery, invalid poses/velocities/motor messages, command and RRC
watchdog expiry, persistence failure, cancellation zero ordering, pending Nav2
acceptance, successful deduplication, restart uncertainty and competing owners.
The cancellation path includes the real chassis conversion, gate and driver
watchdog with ROS message/serial output doubles. These tests do not certify DDS,
serial wiring, physical speed, real broker ACLs or navigation execution.

Final offline results: Gateway/FULL/C8 **191 PASS / 0 FAIL**, operations/map/
launch **199 PASS / 0 FAIL**, isolated WAIT Agent **15 PASS / 0 FAIL**.
Total **405 PASS / 0 FAIL / 0 SKIP** (unittest test-method counts; table-driven
subcases are not counted separately). Shell syntax, all 23 changed Python
files parsed with Python 3.10 syntax, disabled FULL config shape and Git
whitespace checks also passed. The initial system environment lacked paho;
using the existing pinned C7 library path above resolved the test dependency
without installing anything. No pytest/ROS/live suites were represented as run.

## Later attended live sequence — NOT executed

Resolve the Backend blocker above first. Keep motor power disconnected for the
first bringup/inspection. Use the retained container and its current ROS domain;
do not start another container or use the isolated C8 two-node DDS graph.
Provide the existing persistent journal and operator-owned private config,
review, CA and password paths inside that container with correct ownership and
0600/0700 permissions. Paths must refer to existing approved state/credentials;
an empty state directory is not a C8 journal migration. Missing mounts, imports,
permissions or authority review are blockers, not reasons to bypass checks.

Stop the owned C8/normal Agent, old Gateway, legacy controller/odom publisher and
old Nav2 launch with their existing attended supervisors/foreground Ctrl-C.
Retain the existing single sensor/RF2O/EKF/static-TF graph. Confirm actual owners
before stopping anything. The following host commands copy only a helper and
enter the **existing** container; each long-running component uses its own
foreground terminal so its exact owner is evident:

```bash
CONTAINER=gfa26se22-hsmibot-ros
docker cp ops/mqtt/full-navigation.sh "$CONTAINER":/tmp/hsmibot-full-navigation.sh

# Offline configuration shape check inside the retained container:
docker exec -w /home/ubuntu/ros2_ws "$CONTAINER" bash /tmp/hsmibot-full-navigation.sh check /run/mqtt/gateway.full.json

# Terminal 1: replace the owned Nav2 launch after stopping the previous one.
# Same registered default map; no new sensor, EKF, odometry or motor nodes.
docker exec -it -w /home/ubuntu/ros2_ws "$CONTAINER" bash -lc 'source /opt/ros/humble/setup.bash && source install/setup.bash && export need_compile=False && ros2 launch src/navigation/launch/hsmibot_registered_map.launch.py full_navigation:=true'

# Terminal 2: RRC with independent watchdog and isolated motor interface.
docker exec -it -w /home/ubuntu/ros2_ws -e HSMIBOT_FULL_LIVE_APPROVED=YES "$CONTAINER" bash /tmp/hsmibot-full-navigation.sh rrc

# Terminal 3: standalone bridge, initially DISARMED.
docker exec -it -w /home/ubuntu/ros2_ws -e HSMIBOT_FULL_LIVE_APPROVED=YES "$CONTAINER" bash /tmp/hsmibot-full-navigation.sh bridge

# Terminal 4: exactly one combined FULL Gateway/Agent owner.
docker exec -it -w /home/ubuntu/ros2_ws -e HSMIBOT_FULL_LIVE_APPROVED=YES "$CONTAINER" bash /tmp/hsmibot-full-navigation.sh gateway /run/mqtt/gateway.full.json

# Inspection terminal; reads only, no velocity/goals/MQTT publication:
docker exec -it -w /home/ubuntu/ros2_ws -e HSMIBOT_FULL_LIVE_APPROVED=YES "$CONTAINER" bash /tmp/hsmibot-full-navigation.sh inspect
```

Nav2 lifecycle autostart remains false. After checking there is exactly one of
each node, activate only this owned Nav2 graph in the retained container:

```bash
source /opt/ros/humble/setup.bash
source /home/ubuntu/ros2_ws/install/setup.bash
for node in map_server amcl planner_server controller_server smoother_server velocity_smoother collision_monitor behavior_server bt_navigator; do
  ros2 lifecycle set "/$node" configure || break
  ros2 lifecycle set "/$node" activate || break
done
ros2 lifecycle get /bt_navigator
ros2 run tf2_ros tf2_echo map base_footprint
ros2 topic info /odom --verbose
ros2 topic info /full/cmd_vel_nav --verbose
ros2 topic info /full/cmd_vel_smoothed --verbose
ros2 topic info /full/cmd_vel_safe --verbose
ros2 topic info /full/set_motor --verbose
ros2 topic echo /full/motor_status --once
```

Re-establish and verify AMCL at the **real pose** after Nav2 restart; do not use
a guessed origin. An ACTIVE lifecycle alone is insufficient. Require the
previous real-position planning check, valid map/odom/base transforms, no
duplicate EKF/TF owners, `graph_ready=true`, `faulted=false`, `execution=null`,
and Gateway graph/MQTT readiness. All components must remain stationary with
no Backend command. No wheel-power connection is authorized by this document.

After separate motion approval and with a physical cutoff operator present,
use only the Backend's approved API to create/start one short nearby
MOVE_TO_POINT run with fresh committed IDs. Verify ACK, exactly one goal,
result persistence and RESULT_ACK. Test Backend cancellation/renewal cessation,
Gateway termination, broker interruption and bridge termination with power
disconnected first. Verify zeros and measured stop timing before any powered
run; retain new evidence separately without modifying C8 evidence.

**Stop:** stop Backend renewal/cancel through its approved API, then Ctrl-C the
owned Gateway foreground terminal first. Inspect `execution=null`/zeros; then
Ctrl-C bridge, RRC and the owned Nav2 launch, in that order. Never use broad
`pkill`, stop unrelated sensors/EKF or erase locks/journal to force admission.
After a fault/uncertain action, inspect/cancel residual goals or restart the
owned Nav2 process before restarting the FULL components. Never restart just
the Gateway to try to resume interrupted motion.

## Changed files

```text
ops/mqtt/FULL-01D-NAVIGATION.md
ops/mqtt/authority-full-review.json.example
ops/mqtt/full-navigation.sh
ops/mqtt/gateway.full.json.example
ops/tests/test_full_navigation_launch.py
ros2_ws/src/driver/controller/controller/minimal_motor_bridge.py
ros2_ws/src/driver/controller/controller/navigation_gate.py
ros2_ws/src/driver/controller/package.xml
ros2_ws/src/driver/controller/setup.py
ros2_ws/src/driver/ros_robot_controller/ros_robot_controller/motor_watchdog.py
ros2_ws/src/driver/ros_robot_controller/ros_robot_controller/ros_robot_controller_node.py
ros2_ws/src/driver/ros_robot_controller/ros_robot_controller/ros_robot_controller_sdk.py
ros2_ws/src/navigation/launch/hsmibot_registered_map.launch.py
ros2_ws/src/navigation/launch/include/bringup.launch.py
ros2_ws/src/navigation/launch/include/navigation_base.launch.py
ros2_ws/src/robot_agent/robot_agent/adapters/nav2_navigation.py
ros2_ws/src/robot_agent/robot_agent/full_navigation.py
ros2_ws/src/robot_mqtt_gateway/robot_mqtt_gateway/__main__.py
ros2_ws/src/robot_mqtt_gateway/robot_mqtt_gateway/config.py
ros2_ws/src/robot_mqtt_gateway/robot_mqtt_gateway/engine.py
ros2_ws/src/robot_mqtt_gateway/robot_mqtt_gateway/full_engine.py
ros2_ws/src/robot_mqtt_gateway/robot_mqtt_gateway/full_protocol.py
ros2_ws/src/robot_mqtt_gateway/robot_mqtt_gateway/full_ros.py
ros2_ws/src/robot_mqtt_gateway/robot_mqtt_gateway/full_runtime.py
ros2_ws/src/robot_mqtt_gateway/robot_mqtt_gateway/full_transport.py
ros2_ws/src/robot_mqtt_gateway/robot_mqtt_gateway/mqtt_transport.py
ros2_ws/src/robot_mqtt_gateway/test/test_full_navigation.py
ros2_ws/src/robot_mqtt_gateway/test/test_full_ros_and_transport.py
```

No Backend code, canonical C8 schema, private credentials, evidence, map assets,
nested Git repositories or submodules were changed or added. The pre-existing
untracked `tructure"` is excluded and unchanged (SHA256
`a3d4df27ccadbd4b6f2ef8c56a15f65e1606ee2197b14f7c42ef4a260e9babbd`).
