# FULL bringup: `robot-up`, `robot-status`, `robot-down`

Operator CLI on the Pi host (run from the repository, as the user in the `docker` group). FULL is the
default profile; `--minimal` keeps the SB-01 offline plan and starts nothing.

```bash
./scripts/robot-up                 # read-only preflight, then "OPERATOR_APPROVAL_REQUIRED"
./scripts/robot-up --approve-live  # attended start; robot must be on the measured START mark/heading
./scripts/robot-status [--json]    # read-only runtime state
./scripts/robot-down               # stop only what robot-up started
```

## What `robot-up --approve-live` starts, in order

1. The retained ROS container `gfa26se22-hsmibot-ros`, via `start_hsmibot.sh` (device aliases), **only if it is
   stopped**; the session then owns it and `robot-down` stops it again. A running container is used, never owned.
2. `hsmibot_full.launch.py` inside it, by starting **`hsmibot-robot.service`** (`systemctl start`; the unit's
   `ExecStart=ops/bringup/hsmibot-launch.sh` runs `docker exec … setsid --wait`, ROS domain 0 / Fast DDS like the Gateway):
   static TF, LiDAR, Aurora930 camera + Vision Worker, RF2O, EKF, Nav2 with the pinned map
   `map_apartment_20261104` and AMCL seeded from START (`start_pose:=auto`), Collision Monitor, RRC Lite
   (`full_navigation_only:=true`) with its
   watchdog, the motor bridge (`READY_IDLE`, zero output), the single-owner Arduino environment monitor and
   `robot_agent_effects`. Log:
   `/tmp/hsmibot-full/launch.log` inside
   the container, and the launch PID to `/tmp/hsmibot-full-launch.pid`.
3. **`hsmibot-mode-manager.service`**, so Backend/FE can switch NAVIGATION ↔ MAPPING in this session. It is a
   capability, not navigation core: if it will not start, the robot still drives and `robot-status` reports
   `mode … switching unavailable` instead of failing the bring-up.
4. After local readiness, the **existing** containers `hsmibot-full-gateway` and `hsmibot-robot-telemetry`
   (`docker start`; created once with `ops/bringup/hsmibot-containers.sh create`). No container, Broker or
   credential is created or changed; the Broker stays on the VPS.
5. The attended command waits for the Gateway's current `START_POSE_CONFIGURED`, ACTIVE AMCL, fresh scan,
   single AMCL pose owner and fresh `map → base_footprint` evidence, then attempts the existing in-memory
   localization confirmation during the bounded startup window. It never publishes `/initialpose`. A rejection leaves the stack running
   at zero in `MOTION_BLOCKED`; it never falls through to navigation.

Roles: the FULL Gateway (`/robot_mqtt_gateway_full`, own container) is the only MQTT client and hosts the
navigation executor (`/robot_agent_nav2_adapter`) and the 50 ms motor lease. `robot_agent_effects` (ROS
container) executes only non-motion effects (READ_ENVIRONMENT, ANALYZE_VISION, PLAY_AUDIO, CAPTURE_MEDIA) on
`/full/effect_request`; it has no MQTT connection. The normal Robot Agent, the WAIT-only Agent and any
legacy Gateway must not run; their nodes make FULL fail.

`environment_monitor` is the only process allowed to open `/dev/arduino`. It publishes the latest validated
sample or explicit unavailable state on `/environment/telemetry` with ROS history depth 1. Effects and MQTT
telemetry subscribe to that topic; they never open a second serial reader. `robot-status` reports FULL as
`DEGRADED` when the monitor node/topic is missing, stale, or explicitly unavailable. The MINIMAL/offline
profile does not start this monitor or require Arduino hardware.

Never done by the CLI: publishing goals or velocities, `/initialpose`, lifecycle transitions, edits to
authority/START/map/journal/secrets or creating an execution lease. The sole mutating ROS call is the
session-local localization confirmation described above, and only after `--approve-live`. RRC in FULL
(`full_navigation_only:=true`) no longer writes PWM-servo offsets at startup; it still sends motor zero and
runs its 350 ms watchdog. Motor power may already be connected; no software claim is made that physical
power can be cut. Motion still needs the approved current localization, a Backend Mission, the Gateway lease
and Collision Monitor. There is no separate terminal ARM command in the normal Mission path.

Optional private env for the effects node (media upload, live stream): `/etc/hsmibot-full/effects.env`,
regular file, mode 600, readable by the operator. Docker reads it (`--env-file`); the CLI never reads it.
Absent means CAPTURE_MEDIA upload and the live stream are off.

## One owner for the ROS launch

`hsmibot-robot.service` is the only thing that starts, stops or relaunches the ROS launch. `robot-up`,
`robot-down` and `robot-status` drive that unit; they never `docker exec` a launch of their own. This is what
makes the Mapping Studio mode switch possible: the Mode Manager switches mode by writing
`$HSMIBOT_MODE_DIR/mode` and running `hsmibot-stop-launch.sh`, and `Restart=always` relaunches the unit, which
re-reads the mode and comes back on the other launch file. Nothing else owns the launch, so there is never a
Python session and a systemd unit fighting over it.

Manual bring-up is preserved by two things, not by leaving the unit uninstalled:

- **Neither unit is enabled.** `ops/bringup/install.sh` installs both and runs `systemctl disable`, so a boot
  starts nothing. A polkit rule (`/etc/polkit-1/rules.d/50-hsmibot-bringup.rules`) lets the operator user
  `start`/`stop`/`restart` **only these two units** without sudo; it grants no `enable` and nothing else.
- **The unit refuses to start without a session.** `robot-up` writes the capabilities it froze at preflight to
  `/tmp/hsmibot-full-$(id -u)/launch.env`, and `hsmibot-launch.sh` exits `78 HSMIBOT_NO_MANAGED_SESSION`
  when that file is missing or a symlink. A reboot clears `/tmp`, so neither a reboot nor a stray
  `systemctl start hsmibot-robot` can bring the robot up unattended. `RestartPreventExitStatus=78` makes that
  refusal final (unit `failed`) instead of retrying it into the `StartLimitBurst` that `robot-up` needs.

That file is also why a mode switch cannot quietly relaunch a *reduced* robot: camera, vision, the Aurora
overlay, media capture and the effects env-file travel with it, so the MAPPING relaunch has exactly the
capabilities the attended preflight approved.

`systemctl stop` is an explicit stop, so `Restart=always` does **not** bring the unit back after
`robot-down` — only an exit the operator did not ask for (the Mode Manager's switch) is restarted.

### A new session is a NAVIGATION session

`$HSMIBOT_MODE_DIR/mode` is persistent: `robot-down` and a reboot leave it exactly as the Mode Manager
last wrote it. But `robot-up` waits for FULL Navigation readiness, and `hsmibot_mapping.launch.py` starts
slam_toolbox and the standalone safety chain — not `map_server`, `amcl`, `controller_server` or the rest of
`NAV2`. Left at `MAPPING`, a new `robot-up` would relaunch mapping while waiting for Nav2, time out and roll
back.

So `robot-up` resets the mode to `NAVIGATION` before starting the unit, and **only** the mode file.
`status.json`, `restarts.json`, `processed.json`, `requests/` and `pending-maps/` belong to the Mode
Manager: a map saved but not yet installed, or a request not yet executed, survives `robot-down`, a reboot
and this reset. Preflight refuses (`MODE_RESET_FAILED`) when the file records `MAPPING` and cannot be
rewritten, rather than starting in a mode readiness cannot verify; a refused preflight changes nothing.

To map again, switch to MAPPING from the FE after the session is up. A switch mid-session is unaffected:
this reset only applies to opening a new session.

An `hsmibot-mode-manager.service` that is already active when `robot-up` runs is also a duplicate owner
(`MODE_MANAGER_ACTIVE_WITHOUT_SESSION`): it could stop the launch to switch mode in the middle of the
bring-up, and `robot-up` is what starts it.

### Adopting the relaunched launch

After a switch the launch has a new PID. `robot-status` and `robot-down` adopt it, but adoption has to
*prove* the process is the unit's, not merely be consistent with it — otherwise a launch started by hand
inside the container would be adopted, and later signalled, whenever it happened to be the only one while
the unit was up. The proof is the unit's own PID file: its ExecStart wrapper writes the launch PID to
`/tmp/hsmibot-full-launch.pid` immediately before `exec ros2 launch`, and its ExecStop removes it.

All of these must hold:

- this session started the unit, and the unit is up now;
- exactly one launch leads its own process group (two stay an unresolved conflict);
- the candidate's PID differs from the recorded one, so PID reuse is never adopted;
- the candidate is the PID the unit recorded.

If that PID cannot be read, nothing is adopted: an unproven launch is reported as a conflict and never
signalled. `robot-down` then stops only what this session started and leaves the foreign launch running,
which `robot-status` reports as `CONFLICT`.

An `hsmibot-robot.service` that is already active when `robot-up` runs is a **duplicate owner**
(`SYSTEMD_FULL_SERVICE_ACTIVE`) and preflight refuses; nothing is started on top of it.

## Preflight (nothing starts if any check fails)

Host: Docker reachable; ROS container, Gateway container and telemetry container present; no running
`hsmibot-full-gateway`/`hsmibot-robot-telemetry`/C8/legacy/mock/Foxglove container not owned by a session;
`hsmibot-robot.service` not active; no live `robot-stationary` owner; effects env private if present; the
Gateway mounts the same checkout as the ROS container. Preflight requires exact read-only mounts for the
Gateway and Agent sources, `navigation/config` (including `active-map.json` and the site
`start-pose.json`), the registered maps, Gateway config, password, Fast DDS profile and
Broker CA; the persistent journal must be the sole read-write mount at `/var/lib/hsmibot-mqtt`.
Inside the ROS container: **no robot runtime process at all** (any `ros2 launch`, Foxglove/rosbridge, LiDAR,
RF2O, EKF, Nav2, camera, vision, RRC, bridge, Gateway, Agent or other `--ros-args` node);
ROS Humble; no `/tmp` entry in the ament/Python/library paths; launch files; required packages; RF2O resolved
from `/home/ubuntu/ros2_ws/install`, its installed binary carrying both robust-build markers (the
`normalized_beams` parameter and the ScanPreprocessor code `INSUFFICIENT_VALID_SCAN_COVERAGE`) and not older
than any RF2O source file (rebuild after pulling RF2O changes); `nav2_collision_monitor` 1.1.x (Humble);
Collision Monitor zones still derived from the 0.30 × 0.25 m footprint; active map is
`map_apartment_20261104.yaml` with matching hashes and a valid START; vision venv and models; `/dev/ttyUSB0`,
`/dev/rrc`, `/dev/arduino`, `/dev/bus/usb`. The in-container result must contain exactly these ten checks
(`full_probe.PREFLIGHT_CHECKS`), once each, as `{code, ok, detail}`; an empty, incomplete, duplicated,
unexpected or malformed result is refused like a failed check.

## States (`robot-status`, exit code)

Checked in this order; the first match wins.

| State | Exit | Meaning |
| --- | ---: | --- |
| `CONFLICT` | 3 | Robot runtime not started by this session is present (process, container, `hsmibot-robot.service`, `robot-stationary`), with or without a managed session. Never ready; `robot-up` rolls back if it appears during startup |
| `STOPPED` | 4 | No session, nothing running, and every check succeeded (no ROS participant is created) |
| `FAILED` | 3 | Managed session, but a core part is missing, duplicated, faulted or the launch exited |
| `UNVERIFIED` | 3 | Evidence missing: Docker, process scan, ROS graph probe, `systemctl` or container logs failed. Never reported as stopped or ready |
| `DEGRADED` | 2 | Navigation core up; camera, vision, effects, environment monitor or telemetry not working |
| `LOCAL_READY` | 1 | Local robot ready; Gateway not reporting or not connected to the Broker |
| `MOTION_BLOCKED` | 1 | Gateway is up, but START/localization or exact motion ownership is not verified; navigation is refused |
| `EXECUTING` | 0 | Gateway reports an active execution; the bridge is ARMED only under its lease |
| `WAITING_BACKEND` | 0 | All FULL parts up, Gateway on MQTT, localization confirmed; stationary, `READY_IDLE`, zero output |

Core = container, launch, LiDAR, RF2O/EKF + odom TF, 10 Nav2 lifecycle nodes active, RRC + bridge with fresh
`/full/motor_status` (`execution=null` unless the Gateway reports an active execution), no duplicate/legacy
nodes. Vision is judged by liveness, not detections: one `/hsmibot_vision_worker` as sole publisher of its three
topics, its three inference processes alive in the session, and no `FAILED`/invalid last result. An empty room
(no person, face or identity) is therefore not DEGRADED.
Environment readiness requires exactly one `/environment_monitor`, a fresh `/environment/telemetry` message,
and `available=true`; serial disconnect or invalid data is never reported healthy.

Motion readiness needs all of: the exact Gateway localization status `START_POSE_CONFIGURED AMCL_ACTIVE
LOCALIZATION_READY` received within 3 s, the Gateway's own `localization_ready=True`, the `map → base_footprint`
TF, Gateway `graph_ready=True faulted=False`, bridge `graph_ready=true`, and exact namespace-qualified endpoint
ownership: `/full/cmd_vel_nav` (controller/behavior server → velocity_smoother), `/full/cmd_vel_smoothed`
(velocity_smoother → collision_monitor), `/full/cmd_vel_safe` (collision_monitor → minimal_motor_bridge),
`/full/set_motor` (minimal_motor_bridge → ros_robot_controller), `/full/execution_lease` (Gateway → bridge),
`/full/motor_status` (bridge only) and no publisher on `/full/disabled_goal_pose`. Missing, extra, duplicate or
unobserved endpoints block motion. These are read by graph introspection; the probe never subscribes to
`/full/set_motor`, `/full/cmd_vel_*`, `/full/execution_lease` or the effect topics, and keeps only the status
field of vision results.

`robot-status` has separate `start_config`, `localization`, `gateway` and `motion_gate` rows. Consequently
`START_POSE_UNCONFIGURED`/`START_POSE_INVALID` or an invalid active-map/hash is not confused with AMCL that
is merely unverified; a silent/disconnected Gateway is `LOCAL_READY`, while a fully ready idle robot is
`WAITING_BACKEND`.

`robot-up` exits 0 at `WAITING_BACKEND`/`MOTION_BLOCKED`/`EXECUTING`, 1 at `LOCAL_READY`/`DEGRADED` or
`UNVERIFIED` caused only by unreadable Gateway/telemetry logs (session kept), 2 when refused (nothing started)
and 3 when a started session failed and was rolled back (core not ready or unverifiable within `--timeout`,
default 180 s; launch exit; duplicate node; a conflict appearing during startup; core failure, or core/process
evidence still missing after 3 observations, once the Gateway was started). `ROLLBACK_INCOMPLETE` keeps the
session record for `robot-down`.

## `robot-down`

Stops, in this order and only by the IDs/PIDs recorded in `/tmp/hsmibot-full-<uid>/session.json`: the Gateway
(`docker stop -t 15`, it revokes authority and cancels Nav2 while the graph exists), telemetry, the launch
(SIGINT 45 s → SIGTERM 15 s, then TERM/KILL for leftovers of its own process group), then the ROS container
only if this session started it. A reused launch PID is never signalled. A failed process scan is never taken
as "stopped": without a successful scan (or a verified-stopped container the session owned) the launch is
unverified, nothing is signalled and the record is kept. A launch whose PID was never recorded is found again by
its exact `ros2 launch` or bash-wrapper command line. If anything is left, the record is kept and the command
exits 2; rerun after inspection. Without a record nothing is stopped; unmanaged runtime is
listed (or the state is UNVERIFIED when Docker/process evidence fails) and the exit code is 2. Journal, map,
START, logs and secrets are never deleted.

After a Pi reboot the record is gone (it lives in `/tmp`) and nothing comes back on its own: the Gateway and
telemetry containers are created `--restart no`, so Docker does not restart them, and neither systemd unit is
enabled. An unexpected reboot therefore leaves the Robot disconnected from the Broker rather than connected
with no ROS stack behind it. `robot-up` is the only way back up. A container left running by something else is
still reported as unmanaged (`UNMANAGED_CONTAINER_RUNNING`); stop it with
`docker stop hsmibot-full-gateway hsmibot-robot-telemetry` first.

The Broker (`ops/mqtt/broker/compose.yaml`) and the Face AI container keep their own restart policies; this
applies only to the Gateway/telemetry pair that `robot-up` and `robot-down` own.

### Cleanup is fail-closed about the units

`robot-down` stops the Mode Manager, then the launch owner, then verifies the final state of **both** by
reading `systemctl is-active` back — the stop command's exit status is not taken as proof. A unit still
`active`, `activating`, `reloading` or `deactivating`, or a query that times out, means `CLEANUP_INCOMPLETE`:
the session record is kept so `robot-down` can be retried, and nothing reports STOPPED. `inactive` and
`failed` are both proof that it is not running.

A failed Mode Manager stop never short-circuits the rest: the Gateway, telemetry, the launch owner and the
launch group are still stopped and verified. Stopping the owned ROS container is never accepted as proof that
a host systemd unit went down.

## First live run on the Pi (operator; not executed offline)

1. Update the Pi checkout without reset or whole-tree copy (`git status` first; keep local edits).
2. Stop the current unmanaged stack with **its own owners**: Ctrl-C the Foxglove and the Nav2 FULL
   foreground launches, then `./scripts/robot-stationary down`. Check `./scripts/robot-status` → `STOPPED`.
3. If RF2O Robust exists only in `/tmp/rf2o-robust-install`, build it into the workspace install (keeps the
   current binary until the build succeeds; rollback = rebuild from the previous source):
   `docker exec -u ubuntu -w /home/ubuntu/ros2_ws gfa26se22-hsmibot-ros bash -c 'source /opt/ros/humble/setup.bash && colcon build --packages-select rf2o_laser_odometry'`
   (or start the container first with `./start_hsmibot.sh`; stop it again before step 4 if you want the session
   to own it).
4. Install the site-measured, Git-ignored `ros2_ws/src/navigation/config/start-pose.json`; copy only the
   schema from the example. Do not use `(1.2, -2.3, 0)` as a real pose. Recreate the stopped Gateway if its
   old container lacks the required config/map mounts.
5. Put the robot exactly on that START mark and heading. Motor power may remain connected.
   `./scripts/robot-up` (no flag) starts every configured subsystem and leaves the robot standing still
   with navigation blocked (`LOCALIZATION_NOT_ASSERTED`); it never asserts the physical START. Use it to
   surface blockers with the real stack running, then `./scripts/robot-down`.
6. Run the one attended live command: `./scripts/robot-up --approve-live`. Only this form asserts the
   measured START. Expect `WAITING_BACKEND`, a `LOCALIZATION_CONFIRM_ACCEPTED` line, and
   `motor_chain OK … READY_IDLE; zero output`. If it reports `MOTION_BLOCKED`, do not send navigation;
   inspect `start_config`, `localization`, `gateway` and TF/scan.
7. `./scripts/robot-status`; inspect the exact velocity ownership and Collision Monitor read-only
   (`ops/mqtt/FULL-COLLISION-MONITOR.md`). No terminal ARM or second localization command is required.
8. Send one bounded Backend `MOVE_TO_POINT` to a nearby reviewed FREE point. Verify `EXECUTING`, automatic
   lease activation, stop at goal, `STEP_RESULT`, then return to `WAITING_BACKEND`. This is a Pi acceptance
   test, not performed on macOS.
9. `./scripts/robot-down` → `ROBOT_DOWN`, then `robot-status` → `STOPPED`.

## Teleop (manual driving) acceptance, after step 8

Teleop and Missions are mutually exclusive, and Teleop uses the same safety path as Nav2:
Web → Backend `POST /api/houses/{id}/teleop` → MQTT `P/teleop` → Gateway → `/full/cmd_vel_nav` →
`velocity_smoother` → `collision_monitor` → `/full/cmd_vel_safe` → `minimal_motor_bridge` → RRC.

1. With `WAITING_BACKEND` and no Mission running, hold one Web D-Pad/WASD direction at **0.10 m/s**.
   The Web client streams at 10 Hz; one admitted sample authorizes motion for 350 ms.
2. Release the control: the robot must stop immediately (an explicit zero command), and `robot-status`
   must return to `WAITING_BACKEND`.
3. Deadman: close the browser tab or pull the network while driving. The robot must stop within ~0.4 s
   without any further command, and the motor gate must **not** latch a fault — driving must work again
   once the Web client reconnects.
4. Arbitration: while a Mission runs, Teleop must be refused (`409 ROBOT_BUSY`); while Teleop is live, a
   Mission goal must be refused by the Gateway. Confirm only one velocity publisher drives the robot at a
   time in `robot-status`.

Operational ceiling is `HSMIBOT_MAX_LINEAR_SPEED` (default `0.20`, accepted range `[0.05, 0.5]`). Set it once in
`/etc/hsmibot-full/bringup.env`: `common.sh` sources that file, so `hsmibot-containers.sh` passes the same value to
the Gateway container (which enforces it for Teleop) and to the telemetry container (which reports it to the Backend
as TELEMETRY `teleop.maxLinearSpeed`, bounding the Web App's sliders). `minimal_motor_bridge` reads it from the ROS
container launch environment, which systemd loads from the same file, and clamps every motor command including Nav2's.

Because the Web App is bounded by the reported value, a raised ceiling reaches the operator's slider only after the
Gateway accepts it — the UI can never offer a speed the Gateway would reject, and a value outside `[0.05, 0.5]` makes
the Gateway report `0.0` and refuse Teleop rather than fall back to a default. Raising the Nav2 (Mission) speed is a
separate opt-in: `HSMIBOT_SPEED_PROFILE=speed_0_30`, which itself requires `HSMIBOT_MAX_LINEAR_SPEED` in `[0.30, 0.5]`.
Do not raise it above 0.20 before real motor/encoder measurements justify it.

## Pi build (does not start ROS or devices)

Run inside the stopped retained ROS container after updating the checkout:

```bash
docker exec -u ubuntu -w /home/ubuntu/ros2_ws gfa26se22-hsmibot-ros bash -lc \
  'source /opt/ros/humble/setup.bash && colcon build --symlink-install --packages-select \
   rf2o_laser_odometry bringup navigation robot_agent robot_mqtt_gateway controller ros_robot_controller'
```

If `navigation` is not a colcon package in the installed workspace, omit only that name; its launch/config
files are consumed directly from the bind mount. Recreate the stopped Gateway with
`ops/bringup/hsmibot-containers.sh create` only when mount/image inspection shows it is stale; preserve the
existing private config and journal directory.

## Offline verification

```bash
PYTHONPATH=ops:ops/tests:ros2_ws/src/robot_agent:ros2_ws/src/driver/ros_robot_controller \
  python3 -m pytest -q ops/tests/test_full_session.py
```

A fake Docker host covers exact Gateway mounts, attended localization confirmation/rejection,
preflight/conflicts, startup order, readiness, duplicates, rollback, status states, shutdown escalation and
the RRC startup fence. Gateway tests separately cover MOVE_TO_POINT dispatch, automatic lease renewal,
cancellation, watchdog zero and STEP_RESULT. None of this is evidence of a live Pi run.
