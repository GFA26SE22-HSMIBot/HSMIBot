# HSMIBot boot-time FULL bring-up

Power on → the robot starts everything and waits, stationary, for Backend Missions:

| Piece | How it starts | On failure |
| --- | --- | --- |
| ROS container, device aliases, `hsmibot_full.launch.py` (sensors, camera + Vision Worker, Nav2 with AMCL seeded at START, RRC, motor bridge, effects agent) | `hsmibot-robot.service` (systemd, enabled) | RRC/bridge exit → whole launch stops → systemd restarts it (10 s, max 5 per 10 min) |
| FULL Gateway `hsmibot-full-gateway`, telemetry `hsmibot-robot-telemetry` | Docker `--restart unless-stopped` | Docker restarts them; they wait for the ROS graph |

The official map is **`map_apartment_20261104`**, pinned by `active-map.json` and its YAML/image hashes.
The startup sequence is unchanged: ROS/sensors/LiDAR/odometry/EKF, Nav2/AMCL, camera/Vision,
Arduino sensors, effects Agent, MQTT Gateway and motor bridge/watchdog. Nothing in the
bring-up sends a navigation goal or motor lease. Motion additionally requires **verified
localization in the current Gateway/AMCL session**, a valid Backend Mission, the existing
`authority-full-review.json` window and connected motor power. Enabling the boot service does not
verify physical placement or authorize motion.

## Demo quick path (happy case)

The Backend sends a Mission's Robot steps together in one MQTT `WORKFLOW` message; the Gateway queues them,
runs them one at a time and reports each step. There is no Backend renewal stream and no Sync Now
requirement: a MOVE_TO_POINT goal only has to be a FREE cell of the official map, and it ends at its own
`timeout_seconds`.

1. `authority-full-review.json`: every assertion `true`, `valid_until` within the next 24 h (the old
   `backend_navigation_lease_verified` key is no longer needed and is ignored if present).
2. Backend: `MQTT_ENABLED=true`, `MQTT_ROBOT_DATABASE_ID`, `MQTT_NAVIGATION_ENABLED=true` and
   `MQTT_NAVIGATION_AUTHORITY_UNTIL` within 24 h (only needed for MOVE_TO_POINT).
3. Place the robot on the START mark, `robot-up`, check alignment, then confirm localization (step 10
   below). WAIT and the non-motion effects need neither START nor this confirmation.
4. Run the Mission from the Web. A failed step fails the rest of that Mission only; the next Mission clears a
   Nav2 failure latch once Nav2 is idle. A Gateway restart still requires a new localization confirmation.

Commands (after install): `robot-up`, `robot-down` (Gateway first, then the ROS stack; stays down until
`robot-up` or the next boot), `robot-status` (read-only, exit 0 only when every row is `OK`).

The live `ops/bringup/robot-up` (also installed as `/usr/local/bin/robot-up`) accepts **no arguments**.
Any argument, including `--minimal` or `--help`, is rejected on stderr with exit **64** before any
bringup command runs. Calling it without arguments keeps the existing FULL startup sequence.
The separate `scripts/robot-up --minimal` remains an **offline plan only**; it never starts runtime.
The repository CLI `scripts/robot-up --approve-live` (FULL default) is the attended MVP path used instead of
Auto-Boot; the two refuse each other (shared launch PID file, `hsmibot-robot.service` check). That single
command treats `--approve-live` as the operator's assertion that the robot is physically on the measured
START mark/heading, waits for the live AMCL/LiDAR/TF evidence below, and invokes the session-local confirmation.
It does not create a lease or send a goal. See
[docs/full-bringup.md](../../docs/full-bringup.md).

## Install on the Pi (once)

```bash
cd /home/hsmibot/GFA26SE22-HSMIBot
sudo ops/bringup/install.sh --user hsmibot          # unit + /usr/local/bin/robot-*; writes /etc/hsmibot-full/bringup.env
# v2 configs (no secrets in git): /etc/hsmibot-full/{gateway.full.json,authority-full-review.json,fastdds-udp-only.xml,robot-password}
#                                 /etc/hsmibot-telemetry/{telemetry.json,password}
ops/bringup/hsmibot-containers.sh create            # Gateway + telemetry, restart unless-stopped, v2 journal
robot-up && sleep 45 && robot-status
```

Remove the legacy autostart of anything else that publishes motor commands before enabling this.

Before the next live rollout, use a Gateway image containing the updated dependencies in
`docker/robot-mqtt-gateway.Dockerfile` (tf2, lifecycle/sensor messages, std_srvs, PyYAML,
and explicit `action_msgs`, `nav2_msgs`, `nav_msgs` client interfaces for FULL/telemetry).
The message packages do not install a running Nav2 stack or grant motion authority. After approval,
rebuild the Gateway image for Pi ARM64 (or load a reviewed ARM64 build) and verify imports without
starting ROS nodes or connecting to MQTT. The existing Pi image's contents remain unverified;
updating the checkout alone does not update an image or an existing container.
Recreate the stopped Gateway with `hsmibot-containers.sh create`: it now mounts the existing
navigation config and maps read-only at their canonical workspace paths. Keep the same v2
journal, credentials, DDS configuration and authority rules; never replace private evidence.
No image build, install, container creation or runtime command was performed in the offline task.

## START and readiness states

FULL keeps `start_pose:=auto`. A valid `config/start-pose.json` seeds AMCL through a private temporary
Nav2 YAML copy; the original `nav2_params.yaml` is never edited. Missing/invalid START uses an unseeded
copy (`set_initial_pose=false`, no coordinate seed) so AMCL can accept manual `/initialpose` and
sensor diagnostics remain available. Explicit `start_pose:=true` still rejects missing/invalid records.
No zero pose, global localization or motion-based localization is substituted.

`robot-status` distinguishes:

| State | Meaning |
| --- | --- |
| `START_POSE_UNCONFIGURED` | No site-measured START record; manual initialization is available, navigation blocked. |
| `START_POSE_INVALID` | Invalid schema/map/hash, values, bounds or occupancy; navigation blocked. |
| `START_POSE_CONFIGURED` | Software validation passed; **not** proof of physical placement. |
| `AMCL_ACTIVE` | Fresh AMCL lifecycle response reports ACTIVE; **not** proof of alignment. |
| `LOCALIZATION_UNVERIFIED` | No current operator confirmation, missing/stale evidence, or configuration invalid. |
| `LOCALIZATION_READY` | Valid START/official map, current AMCL instance and pose, ACTIVE lifecycle, fresh scan/TF, and operator confirmation for this session. |

The Gateway checks this at navigation dispatch and every motor-lease renewal. WAIT and non-motion
effects remain available without localization. A missing JSON, ACTIVE lifecycle or `map → base_footprint`
TF alone never opens admission. Status receives a new volatile observation on `/full/localization_status`;
absence/silence is unverified, not success. This internal ROS observation/service does not change MQTT v2.

Confirmation is in memory, not in `start-pose.json` or a saved approval file. It is revoked by
Gateway restart, AMCL publisher restart, `/initialpose`, a START/map change, or loss of required evidence.
Freshness is bounded at 3 seconds (TF may be forward-dated by the configured AMCL transform tolerance).
Recovery alone never restores confirmation. Use trusted DDS participants, as required by the existing
Gateway graph admission; the service is an operator assertion, not automatic scan-matching certification.
The attended repository CLI performs this service call for the operator after its checks; the legacy
Auto-Boot path described in this file does not.

## Later physical measurement and acceptance (NOT yet performed)

Run the ROS commands below **inside the existing ROS container with its normal ROS environment**.
Keep motor power physically disconnected and Backend navigation authority disabled until step 10.

1. Place the robot at the intended physical START, facing the intended heading, with motor power off.
2. Launch FULL ROS/Nav2 using the existing bringup. With START absent, expect
   `START_POSE_UNCONFIGURED LOCALIZATION_UNVERIFIED`; the Gateway must reject navigation.
3. In RViz select the `map` frame and use **2D Pose Estimate** to publish `/initialpose`.
   Do not use `2D Goal Pose`; the FULL goal relay remains disabled.
4. Confirm LiDAR scan/map alignment while stationary and check `map → odom → base_footprint` TF.
   If needed, request an AMCL update without motion:
   `ros2 service call /request_nomotion_update std_srvs/srv/Empty '{}'`.
5. Record the real map-frame x/y/yaw using `ros2 run tf2_ros tf2_echo map base_footprint` and RViz.
   Heading is radians in `[-pi, pi]`. Check the measured physical clearance separately.
6. Write `ros2_ws/src/navigation/config/start-pose.json` using the example's **schema only**, map name
   `map_apartment_20261104.yaml`, endpoint key `START`, and **the values just measured**.
   `(1.2, -2.3, 0)` in the example is test data, not a measured production START.
   The site file is Git-ignored; keep a reviewed site backup and make this non-secret config/map readable
   by Gateway UID 10001 through the read-only mounts. Do not change permissions on private credentials.
   No production record is supplied by this task.
7. Mark the position **and heading** on the floor.
8. With robot still at that mark and motor power disconnected, `robot-down` then `robot-up`.
   Do not restart or recreate the existing journal, private configs or the official map.
9. Verify automatic AMCL initialization with RViz and the recorded pose. Confirm scan/map alignment,
   ACTIVE lifecycle and fresh TF/scan. A `START_POSE_CONFIGURED` line alone is insufficient.
10. After the physical check, acknowledge it in the **Gateway's trusted ROS domain**:

    ```bash
    ros2 service call /full/verify_localization std_srvs/srv/SetBool '{data: true}'
    ```

    Require `success: true` and `LOCALIZATION_READY`, then run host `robot-status`.
    Only after the live checks pass may the operator authorize the existing bounded Backend Mission
    procedure and motor power. Confirmation itself sends no goal or motor command.

Each demo starts physically at the START mark and heading, followed by the same physical verification
and session confirmation. The robot **does not need to return to START** after a Mission: the seed is
applied only at bringup, not per Mission, and admission does not compare every subsequent pose to START.

If moved manually, stop/cancel the current Mission and disconnect motor power first. Revoke confirmation:

```bash
ros2 service call /full/verify_localization std_srvs/srv/SetBool '{data: false}'
```

Reinitialize with RViz at the actual position, recheck alignment and confirm again. Never assume the
stored START describes a robot placed elsewhere. Manual relocation cannot reliably be detected from
software alone. If START is absent/invalid, manual `/initialpose` is diagnostic only: create/correct the
measured record and repeat startup before authorizing navigation.

Validation follows Nav2 Humble's [trinary map loader](https://github.com/ros-navigation/navigation2/blob/humble/nav2_map_server/src/map_io.cpp):
inverse map-origin rotation, resolution, floor to grid cell, inverted image Y, `negate`, and strict occupancy
thresholds (equality is UNKNOWN). Upper map bounds are exclusive, with conservative rejection of
numerically indistinguishable outer edges. Only P2/P5 PGM trinary maps are supported for this MVP.
Checking a FREE centre point is **not** verification of footprint, obstacle clearance, floor marking,
sensor calibration or physical localization. Those remain live acceptance items.

## Offline regression

Use an isolated Python environment with PyYAML, pytest, setuptools and the existing MQTT test dependencies:

```bash
TMPDIR=/private/tmp PYTHONPATH=ros2_ws/src/robot_agent:ros2_ws/src/robot_mqtt_gateway \
  python3 -m pytest -q ops/tests ros2_ws/src/robot_mqtt_gateway/test/test_full_ros_and_transport.py \
  ros2_ws/src/robot_mqtt_gateway/test/test_sensing.py ros2_ws/src/robot_mqtt_gateway/test/test_cancel.py
```

These suites use synthetic maps, fake ROS messages/lifecycle/TF and mocked MQTT. Passing them is
`START_POSE_OFFLINE_PASS`, never FULL Bringup or physical localization READY.
On Linux use the normal `/tmp` instead. On macOS, `ops/tests/test_inspection.py` requires Linux
`O_PATH`/`procfs`; exclude that file with `--ignore=ops/tests/test_inspection.py` for the portable run.
Do not count those Linux-only failures as passing tests. Eight tests of the real ROS 2 Humble launch
bindings skip when those packages are unavailable; they are not runtime acceptance evidence.
