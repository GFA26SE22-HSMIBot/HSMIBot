# HSMIBot manual FULL bring-up

Nothing starts at boot. `robot-up` starts everything and the robot waits, stationary, for Backend Missions:

| Piece | How it starts | On failure |
| --- | --- | --- |
| ROS container, device aliases, `hsmibot_full.launch.py` (sensors, camera + Vision Worker, Nav2 with AMCL seeded at START, RRC, motor bridge, effects agent) | `hsmibot-robot.service` (systemd, **disabled**; started by `robot-up`) | RRC/bridge exit → whole launch stops → systemd restarts it (10 s, max 5 per 10 min), which is also how a mode switch relaunches |
| FULL Gateway `hsmibot-full-gateway`, telemetry `hsmibot-robot-telemetry` | Docker `--restart no`; `robot-up` starts them, `robot-down` stops them | Nothing restarts them: a reboot leaves them down, like the units |

The official (default) map is **`map_apartment_20261104`**, pinned by `active-map.json` and its YAML/image hashes;
FULL follows whatever map that registry pins, which changes only through the Mapping Studio Apply Map / Rollback
flow below.
The startup sequence is unchanged: ROS/sensors/LiDAR/odometry/EKF, Nav2/AMCL, camera/Vision,
Arduino sensors, effects Agent, MQTT Gateway and motor bridge/watchdog. Nothing in the
bring-up sends a navigation goal or motor lease. Motion additionally requires **verified
localization in the current Gateway/AMCL session**, a valid Backend Mission and connected motor
power. Starting the bring-up does not
verify physical placement or authorize motion.

## Demo quick path (happy case)

The Backend sends a Mission's Robot steps together in one MQTT `WORKFLOW` message; the Gateway queues them,
runs them one at a time and reports each step. There is no Backend renewal stream and no Sync Now
requirement: a MOVE_TO_POINT goal only has to be a FREE cell of the official map, and it ends at its own
`timeout_seconds`.

1. Backend: `MQTT_ENABLED=true`, `MQTT_ROBOT_DATABASE_ID` and `MQTT_NAVIGATION_ENABLED=true`
   (the last one only for MOVE_TO_POINT). No daily deadline to renew on either side.
2. Place the robot on the START mark, `robot-up`, check alignment, then confirm localization (step 10
   below). WAIT and the non-motion effects need neither START nor this confirmation.
3. Run the Mission from the Web. A failed step fails the rest of that Mission only; the next Mission clears a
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
# Installs both units DISABLED (nothing starts at boot), the polkit rule that lets the operator drive
# exactly those two units without sudo, and /usr/local/bin/robot-*. Re-runnable: it never touches
# credentials, the v2 journal, saved maps or an existing bringup.env.
sudo ops/bringup/install.sh --user hsmibot
# v2 configs (no secrets in git): /etc/hsmibot-full/{gateway.full.json,fastdds-udp-only.xml,robot-password}
#                                 /etc/hsmibot-telemetry/{telemetry.json,password}
ops/bringup/hsmibot-containers.sh create            # Gateway + telemetry, restart no, v2 journal
robot-up && sleep 45 && robot-status
```

`robot-up` starts `hsmibot-robot.service` (the launch owner) and `hsmibot-mode-manager.service`; `robot-down`
stops both. Verify the manual-bring-up contract once after installing:

```bash
systemctl is-enabled hsmibot-robot.service hsmibot-mode-manager.service   # expect: disabled disabled
sudo reboot                                                              # then, after the Pi is back:
robot-status                                                             # expect STOPPED, no managed session
systemctl start hsmibot-robot.service; systemctl is-active hsmibot-robot.service
# expect: failed — "HSMIBOT_NO_MANAGED_SESSION … start the robot with ./scripts/robot-up" (exit 78)
```

Remove the legacy autostart of anything else that publishes motor commands before enabling this.

## Migrating a Pi that is running an older `robot-up` session

Older `robot-up` started the launch itself with `docker exec -d … setsid`, so the launch is not owned by any
unit and the Mode Manager cannot relaunch it. Stop that session with the **old** checkout first, then update,
or `robot-down` will not recognise what is running.

```bash
cd /home/hsmibot/GFA26SE22-HSMIBot
robot-down && robot-status          # expect STOPPED; nothing owned, no launch in the container
git fetch origin && git checkout <this change>
sudo ops/bringup/install.sh --user hsmibot   # re-run: installs the polkit rule, disables both units
# If an earlier install had enabled them, the re-run disables them; confirm:
systemctl is-enabled hsmibot-robot.service hsmibot-mode-manager.service   # expect: disabled disabled

# A container's restart policy is fixed when it is created, so containers made by an older checkout
# still carry `unless-stopped` and would come back after a reboot. Recreate them once:
docker inspect -f '{{.Name}} {{.HostConfig.RestartPolicy.Name}}' \
    hsmibot-full-gateway hsmibot-robot-telemetry          # if either prints unless-stopped:
ops/bringup/hsmibot-containers.sh create                  # refuses unless both are stopped
docker inspect -f '{{.Name}} {{.HostConfig.RestartPolicy.Name}}' \
    hsmibot-full-gateway hsmibot-robot-telemetry          # expect: no, no

robot-up && sleep 45 && robot-status
```

`create` only recreates those two containers from the same `bringup.env` paths: the Broker, credentials, the
v2 journal, the mode directory and saved maps are untouched, and the Face AI container is not involved.

If `robot-down` on the old checkout reports `CLEANUP_INCOMPLETE`, do not update yet: inspect
`docker exec gfa26se22-hsmibot-ros tail -n 100 /tmp/hsmibot-full/launch.log`, rerun `robot-down`, and only
update once `robot-status` is `STOPPED`. Never delete `/var/lib/hsmibot-v2/journal`, the credentials in
`/etc/hsmibot-full`, `/etc/hsmibot-telemetry`, or saved maps as part of this migration.

## Updating the Gateway / telemetry to a new image

Both containers are recreated from the image named by `HSMIBOT_GATEWAY_IMAGE` in
`/etc/hsmibot-full/bringup.env`. They are `restart no`, and `create` refuses while they run, so
the session must be down first.

For the local fire siren, set `HSMIBOT_FIRE_ALARM_ROBOT_ID` to the numeric Robot ID and use an
image containing `alsa-utils` (for example `hsmibot-robot-mqtt-gateway:fire-alarm`). The Gateway
then gets the MAX98357A playback devices and plays its packaged WAV when a valid AI fire event
arrives. The telemetry container does not receive sound devices.

```bash
robot-down                                           # stops the units and both containers
sudo sed -i 's#^HSMIBOT_GATEWAY_IMAGE=.*#HSMIBOT_GATEWAY_IMAGE=<new image tag>#' /etc/hsmibot-full/bringup.env
ops/bringup/hsmibot-containers.sh create             # recreates both from the new image; keeps mounts/journal
robot-up && sleep 45 && robot-status
```

`create` only recreates the two containers: it never touches the Broker, credentials, the v2 journal or the
mode directory. To change only the speed ceiling, set `HSMIBOT_MAX_LINEAR_SPEED` in the same file and re-run
`create` — `hsmibot-containers.sh` passes it to both the Gateway (which enforces it) and telemetry (which
reports it to the Backend), so the Web App's sliders follow the Robot.

## GO / NO-GO before a live run

Every line is NO-GO unless it reads exactly as stated. Nothing here authorizes motion on its own.

| # | Check | GO |
|---|---|---|
| 1 | `systemctl is-enabled hsmibot-robot.service hsmibot-mode-manager.service` | `disabled disabled` |
| 2 | `robot-status` before starting | `STOPPED`, no managed session |
| 3 | `robot-up` output | `PREFLIGHT_PASS`, no `blocker:` line |
| 4 | `robot-status` row `conflicts` | `none` |
| 5 | `robot-status` row `launch_owner` | `hsmibot-robot.service (this session)`, unit `active` |
| 6 | `robot-status` row `mode` | `NAVIGATION`, Mode Manager `active` |
| 7 | `robot-status` row `motor_bridge` | `READY_IDLE` at zero |
| 8 | `robot-status` `MOTION_READY` | `false` until an approved `--approve-live` confirms the measured START |
| 9 | Robot physically at the measured START before `--approve-live` | confirmed by the operator, by eye |
| 10 | `robot-down` then `robot-status` | `STOPPED`; both units `inactive`; launch gone |
| 11 | Mode switch from FE, then `robot-status` | `mode` `MAPPING`, `conflicts` `none`, one launch only |
| 12 | After a MAPPING session: `robot-down`, `robot-up`, `robot-status` | `mode` `NAVIGATION` (robot-up resets it), `conflicts` `none` |
| 13 | `ls /var/lib/hsmibot-mode/{requests,pending-maps}` before and after that `robot-up` | unchanged; the reset touches only the `mode` file |
| 14 | `docker inspect -f '{{.HostConfig.RestartPolicy.Name}}' hsmibot-full-gateway hsmibot-robot-telemetry` | `no` for both |
| 15 | After `robot-down`: `systemctl is-active hsmibot-robot.service hsmibot-mode-manager.service` | `inactive` (or `failed`) for both; `robot-down` exited 0 |
| 16 | Clear path around the robot, operator at the STOP control | confirmed |

`robot-up` now consumes one of `hsmibot-robot.service`'s `StartLimitBurst=5` starts per 600 s window, which
it shares with the Mode Manager's switches (the Mode Manager already reserves one start for `robot-up` and
caps itself at 4). A tight `robot-down`/`robot-up` debugging loop can exhaust it; the start then fails with
"start request repeated too quickly". Clear the counter and retry — it starts nothing by itself:

```bash
systemctl reset-failed hsmibot-robot.service
robot-up
```

### A mapping session and the next bring-up

`/var/lib/hsmibot-mode/mode` is persistent, but `robot-up` waits for FULL Navigation readiness, which the
MAPPING launch cannot satisfy (no `amcl`/`map_server`/`controller_server`). `robot-up` therefore resets the
mode to `NAVIGATION` and starts a navigation session; switch to MAPPING again from the FE afterwards.

The reset rewrites **only** `mode`. A map saved but not yet installed (`pending-maps/`) or a request not yet
executed (`requests/`), and `status.json` / `restarts.json` / `processed.json`, are the Mode Manager's and
survive `robot-down`, a reboot and the reset. Verify once after a mapping session:

```bash
ls -l /var/lib/hsmibot-mode /var/lib/hsmibot-mode/requests /var/lib/hsmibot-mode/pending-maps  # before
robot-down && robot-up && robot-status      # 'mode' row expects NAVIGATION
ls -l /var/lib/hsmibot-mode /var/lib/hsmibot-mode/requests /var/lib/hsmibot-mode/pending-maps  # unchanged
```

If preflight reports `MODE_RESET_FAILED`, the mode file records MAPPING and cannot be rewritten — fix its
ownership/permissions (`hsmibot:hsmibot 0644`, directory `0755`) rather than starting the robot in a mode
readiness cannot verify. If it reports `MODE_MANAGER_ACTIVE_WITHOUT_SESSION`, a Mode Manager is running that
no session owns; `robot-down` clears one left by a previous session.

NO-GO if `robot-status` reports `CONFLICT`, `UNVERIFIED`, two launches, `launch_owner` `WARN` while the unit is
`active`, or `SYSTEMD_FULL_SERVICE_ACTIVE` at preflight: that is a second owner, and nothing may be started on
top of it.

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

## Mapping Studio (T06)

Source only; nothing below has been run on the Pi. Design, file shapes and limitations:
[docs/mapping-studio-t06-design.md](../../docs/mapping-studio-t06-design.md); wire contract:
[mapping-studio-v1](../../docs/contracts/mapping-studio-v1.md). Without `/var/lib/hsmibot-mode/mode` the robot
boots FULL navigation exactly as before; without a Mode Manager every mapping operation answers
`MODE_MANAGER_UNAVAILABLE`.

### Deployment (once, after approval)

```bash
cd /home/hsmibot/GFA26SE22-HSMIBot            # updated checkout with this change
sudo ops/bringup/install.sh --user hsmibot    # also: /var/lib/hsmibot-mode + hsmibot-mode-manager.service (DISABLED)
# install.sh creates (HSMIBOT_MODE_DIR may override the path; use the same value in bringup.env):
#   /var/lib/hsmibot-mode               hsmibot:hsmibot 0755  (mode, status.json written by the host user)
#   /var/lib/hsmibot-mode/requests      10001:hsmibot   0770  (Gateway writes, Mode Manager deletes)
#   /var/lib/hsmibot-mode/pending-maps  10001:hsmibot   0770
robot-down
ops/bringup/hsmibot-containers.sh create      # mounts the mode dir rw (Gateway) / ro (telemetry) at the same path
robot-up && sleep 45 && robot-status          # robot-up starts the Mode Manager; 'mode' row expects NAVIGATION
python3 -m robot_ops.mode_manager status      # from ops/: read-only status (no writes)
```

The Mode Manager runs as the same user as `hsmibot-robot.service` (docker group, no sudo) and only runs
`hsmibot-stop-launch.sh`, `hsmibot-containers.sh restart-gateway` and `hsmibot-launch-probe.sh`. If the
telemetry config moves the directory, set `mode_status_path` in `telemetry.json` (default
`/var/lib/hsmibot-mode/status.json`; `null` disables the TELEMETRY `mode` key). Preview/saved-map uploads reuse
the optional `config-sync.env` HTTPS settings (`HSMIBOT_BACKEND_URL`, `HSMIBOT_CONFIG_ROBOT_ID`, gateway key); without
them nothing is uploaded and mapping still works locally.

### Rollout order

1. Robot Gateway image/containers with the new schema and operations (older Backends never send them).
2. Backend with the Mapping Studio API, then FE.
3. Install/start the Mode Manager last; until then the Backend sees no `mode` key (NAVIGATION).
Rollback: `sudo systemctl disable --now hsmibot-mode-manager.service`, write `NAVIGATION` (or delete
`/var/lib/hsmibot-mode/mode`) as the host user, `robot-down && robot-up`.

### Operator runbook: build and apply a map

Keep the usual physical stop method at hand; mapping drives the robot only through Backend Teleop with the
same lease, smoother, collision monitor, motor bridge and RRC watchdog as FULL.

1. Robot idle (no Mission, Direct Goal or Teleop). Web: **Start Mapping** → `MODE_CHANGE_REQUESTED`; telemetry
   `mode` goes `SWITCHING` → `MAPPING/ACTIVE` (`MODE_ACTIVE`, ~45 s). Missions, Initial Pose and Confirm are
   refused while mapping. `robot-status` shows FAIL for AMCL/Nav2 rows by design.
2. Drive slowly with Teleop (≤ `HSMIBOT_MAX_LINEAR_SPEED`), closing loops; watch the live preview.
3. **Save Map** with a new name (`^[a-z][a-z0-9_]{2,47}$`) → `MAP_SAVED`; the files land read-only in
   `ros2_ws/src/slam/maps/`. An existing name is never overwritten (`MAP_EXISTS`).
4. **Stop Mapping** (unsaved progress is discarded) → back to `NAVIGATION/ACTIVE` on the current map, or go
   straight to step 5.
5. **Apply Map** `<name>` (Multi-Map: with its `imageSha256`, see below) → `MAP_APPLIED`: the previous registry is kept as `active-map.previous.json`, START is
   moved to `start-pose.json.<oldmap>.bak`, the ROS launch and the Gateway restart. Localization is
   `START_POSE_UNCONFIGURED / UNVERIFIED`.
6. In Backend, promote the saved bundle (or import the map) so the House Map matches (else `MAP_MISMATCH`).
7. Put the robot at its new physical START, **Initial Pose** with *Save as START* →
   `INITIAL_POSE_PUBLISHED_START_SAVE_REQUESTED` then `START_SAVED`; check scan/map alignment; **Confirm
   localization**. Only then run Missions.
8. Wrong map? **Rollback Map** → `MAP_ROLLED_BACK`: previous registry and that map's START backup are restored;
   localization must again be physically checked and confirmed.

Failure: `SWITCH_FAILED` means the expected launch was not observed within 240 s. Check
`journalctl -u hsmibot-mode-manager -u hsmibot-robot`; after repeated switches clear the systemd start limit with
`sudo systemctl reset-failed hsmibot-robot.service` and `robot-up`. A new request may be sent once the state is
not `SWITCHING`.

## Multi-Map per House

Source only, offline-verified; contract [multi-map-v1](../../docs/contracts/multi-map-v1.md) section 4. The
Robot owns no House or Map identity: it keeps a catalog of map files (`ros2_ws/src/slam/maps/`) and one
hash-pinned registry (`active-map.json`). The active map changes only through an authenticated Backend
`APPLY_MAP` (House Map activation / rollback) or the operator CLI (`./scripts/robot-map register NAME --replace`,
with the stack stopped). A map change never starts a Mission or a Nav2 goal and needs an idle robot (empty
journal, no goal/Teleop/fault).

**Apply (Backend "Activate Map")**: `APPLY_MAP {name, imageSha256}`. The Gateway hashes the PGM named by
`<name>.yaml` and refuses a different bundle (`MAP_HASH_MISMATCH`, also `MAP_NOT_FOUND`, `MAP_NAME_INVALID`); the
Mode Manager hashes again before touching anything. Then exactly the T06 apply: previous registry kept as
`active-map.previous.json`, START moved to `start-pose.json.<oldmap>.bak`, launch + Gateway restart. Success
in telemetry `mode`: `lastRequestId` = the request, `lastResult MAP_APPLIED`, `activeMap` = name,
`activeMapSha256` = imageSha256. Applying the map that is already active (and running) answers `MAP_APPLIED`
without any restart. Then: Initial Pose with *Save as START*, check alignment, Confirm localization.

**Start limit**: `hsmibot-robot.service` allows 5 starts per 600 s (`StartLimitBurst`, unchanged). The Mode
Manager counts the restarts it causes in `$HSMIBOT_MODE_DIR/restarts.json` and keeps one start for the service's
own start, so at most 4 restarts per 600 s: Start/Stop Mapping and Rollback need 1, `APPLY_MAP` needs 2 (its own
plus a possible automatic rollback). Over budget → `MODE_SWITCH_RATE_LIMITED` before anything is stopped (mode,
map and START unchanged). Wait until the oldest restart is 10 minutes old and retry. Starts that systemd makes
on its own (a crashing launch) are not counted here; they still end in `SWITCH_FAILED` and the
`reset-failed` recovery above.

**Failed apply**: if the new launch is not observed within 240 s or a restart script fails, the Mode Manager
restores the previous registry, `active-map.previous.json` and that map's START, relaunches and reports
`MAP_APPLY_FAILED_ROLLED_BACK` (state `ACTIVE` once the old map's launch runs, `FAILED` if that relaunch is not
observed either — then use the `reset-failed` + `robot-up` recovery; the registry already points at the old
map). A registry that does not verify right after it is written is restored before any restart (same code).
It never reports `MAP_APPLIED` for a launch it did not observe.

**Retries**: a request ID is executed once; its result is recorded in `$HSMIBOT_MODE_DIR/processed.json` (last
256) and a retry of the same ID only re-reports it (`REQUEST_DUPLICATE` when the Mode Manager restarted while
that switch was pending). Robot-local `ROLLBACK_MAP` (operator use) is unchanged.

**robot-up / robot-status**: `scripts/robot-up` pins whatever map `active-map.json` registers once its hashes
verify (`active map: NAME (image sha256 …)`); an unregistered, changed or path-like registration blocks with
`ACTIVE_MAP_NOT_VERIFIED`. Without `--approve-live` a map without START starts the subsystems (motion stays
blocked, `START_POSE_UNCONFIGURED`); `--approve-live` additionally requires `START_POSE_CONFIGURED`
(`APPROVE_LIVE_REQUIRES_START`). Both status commands print a readiness level:

| Level | Meaning |
| --- | --- |
| `SUBSYSTEM_READY` | map_server/AMCL and the rest of the Nav2 lifecycle active, `/scan_raw` fresh, TF `map → odom → base_footprint`, single ROS nodes (no conflict). Never authorizes motion. |
| `MOTION_READY` | `SUBSYSTEM_READY` + LocalizationGuard `START_POSE_CONFIGURED AMCL_ACTIVE LOCALIZATION_READY` on the registered map + RRC/motor bridge + Gateway graph/admission gates. Motion still needs a Backend Mission lease. |
| `NOT_READY` | anything less. |

`robot-status --json` adds `readiness`, `navigation_subsystem_ready` and `active_map`; the existing `state`,
`subsystem_ready` (all capabilities, camera/vision/Backend link included) and `motion_ready` keep their names.

**Rollout order**: Robot Gateway image/containers first (it reads both the old and new `status.json`), then the
Mode Manager on the host (its new `status.json` field is rejected by an older Gateway image, which then fails
closed), then the Backend that sends `APPLY_MAP {name, imageSha256}` (an older Robot rejects that shape with
`INVALID_OPERATION`, and this Robot rejects the old `{name}` shape the same way).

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
