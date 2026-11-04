# FULL bringup: `robot-up`, `robot-status`, `robot-down`

Operator CLI on the Pi host (run from the repository, as the user in the `docker` group). FULL is the
default profile; `--minimal` keeps the SB-01 offline plan and starts nothing.

```bash
./scripts/robot-up                 # read-only preflight, then "OPERATOR_APPROVAL_REQUIRED"
./scripts/robot-up --approve-live  # start the managed FULL session
./scripts/robot-status [--json]    # read-only runtime state
./scripts/robot-down               # stop only what robot-up started
```

## What `robot-up --approve-live` starts, in order

1. The retained ROS container `gfa26se22-hsmibot-ros`, via `start_hsmibot.sh` (device aliases), **only if it is
   stopped**; the session then owns it and `robot-down` stops it again. A running container is used, never owned.
2. `hsmibot_full.launch.py` inside it (`docker exec -d … setsid`, ROS domain 0 / Fast DDS like the Gateway):
   static TF, LiDAR, Aurora930 camera + Vision Worker, RF2O, EKF, Nav2 with the pinned map
   `map_apartment_20261104` and AMCL seeded from START (`start_pose:=auto`), Collision Monitor, RRC with its
   watchdog, the motor bridge (DISARMED) and `robot_agent_effects`. Log: `/tmp/hsmibot-full/launch.log` inside
   the container. The launch PID is also written to `/tmp/hsmibot-full-launch.pid`, the file the systemd path
   (`ops/bringup/hsmibot-launch.sh`) checks, so the two paths refuse each other.
3. After local readiness, the **existing** containers `hsmibot-full-gateway` and `hsmibot-robot-telemetry`
   (`docker start`; created once with `ops/bringup/hsmibot-containers.sh create`). No container, Broker or
   credential is created or changed; the Broker stays on the VPS.

Roles: the FULL Gateway (`/robot_mqtt_gateway_full`, own container) is the only MQTT client and hosts the
navigation executor (`/robot_agent_nav2_adapter`) and the 50 ms motor lease. `robot_agent_effects` (ROS
container) executes only non-motion effects (READ_ENVIRONMENT, ANALYZE_VISION, PLAY_AUDIO, CAPTURE_MEDIA) on
`/full/effect_request`; it has no MQTT connection. The normal Robot Agent, the WAIT-only Agent and any
legacy Gateway must not run; their nodes make FULL fail.

Never done by the CLI: publishing goals or velocities, `/initialpose`, lifecycle transitions,
`/full/verify_localization`, edits to authority/START/map/journal/secrets. RRC in FULL
(`full_navigation_only:=true`) no longer writes PWM-servo offsets at startup; it still sends motor zero and
runs its 350 ms watchdog. Motion still needs the operator's localization confirmation, a Backend Mission,
the Gateway lease, Collision Monitor and connected motor power.

Optional private env for the effects node (media upload, live stream): `/etc/hsmibot-full/effects.env`,
regular file, mode 600, readable by the operator. Docker reads it (`--env-file`); the CLI never reads it.
Absent means CAPTURE_MEDIA upload and the live stream are off.

## Preflight (nothing starts if any check fails)

Host: Docker reachable; ROS container present; Gateway container present; no running
`hsmibot-full-gateway`/`hsmibot-robot-telemetry`/C8/legacy/mock/Foxglove container not owned by a session;
`hsmibot-robot.service` not active; no live `robot-stationary` owner; effects env private if present; the
Gateway mounts the same checkout as the ROS container.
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
| `DEGRADED` | 2 | Navigation core up; camera, vision, effects or telemetry not working |
| `LOCAL_READY` | 1 | Local robot ready; Gateway not reporting or not connected to the Broker |
| `MOTION_BLOCKED` | 1 | Backend can run non-motion Missions; navigation blocked (normally localization not yet confirmed) |
| `EXECUTING` | 0 | Gateway reports an active execution; the bridge is ARMED only under its lease |
| `WAITING_BACKEND` | 0 | All FULL parts up, Gateway on MQTT, localization confirmed; stationary, DISARMED |

Core = container, launch, LiDAR, RF2O/EKF + odom TF, 10 Nav2 lifecycle nodes active, RRC + bridge with fresh
`/full/motor_status` (`execution=null` unless the Gateway reports an active execution), no duplicate/legacy
nodes. Vision is judged by liveness, not detections: one `/hsmibot_vision_worker` as sole publisher of its three
topics, its three inference processes alive in the session, and no `FAILED`/invalid last result. An empty room
(no person, face or identity) is therefore not DEGRADED.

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

After a Pi reboot the record is gone (it lives in `/tmp`) and Docker restarts the Gateway/telemetry
(`restart unless-stopped`) without the ROS stack; `robot-up` then reports them as unmanaged. Stop them with
`docker stop hsmibot-full-gateway hsmibot-robot-telemetry` first. Docker Auto-Boot must settle this policy.

## First live run on the Pi (operator; not executed offline)

1. Update the Pi checkout without reset or whole-tree copy (`git status` first; keep local edits).
2. Stop the current unmanaged stack with **its own owners**: Ctrl-C the Foxglove and the Nav2 FULL
   foreground launches, then `./scripts/robot-stationary down`. Check `./scripts/robot-status` → `STOPPED`.
3. If RF2O Robust exists only in `/tmp/rf2o-robust-install`, build it into the workspace install (keeps the
   current binary until the build succeeds; rollback = rebuild from the previous source):
   `docker exec -u ubuntu -w /home/ubuntu/ros2_ws gfa26se22-hsmibot-ros bash -c 'source /opt/ros/humble/setup.bash && colcon build --packages-select rf2o_laser_odometry'`
   (or start the container first with `./start_hsmibot.sh`; stop it again before step 4 if you want the session
   to own it).
4. Motor power physically disconnected. `./scripts/robot-up` → `PREFLIGHT_PASS`, fix every blocker.
5. `./scripts/robot-up --approve-live` → expect `MOTION_BLOCKED` with `localization FAIL … LOCALIZATION_UNVERIFIED`.
6. `./scripts/robot-status`; inspect the motion chain read-only (`ops/mqtt/FULL-COLLISION-MONITOR.md`).
7. Physical START check and localization confirmation exactly as in `ops/bringup/README.md` (steps 9–10);
   `robot-status` → `WAITING_BACKEND`. Motor power and Backend Missions follow the existing approval.
8. `./scripts/robot-down` → `ROBOT_DOWN`, then `robot-status` → `STOPPED`.

## Offline verification

```bash
PYTHONPATH=ops:ops/tests:ros2_ws/src/robot_agent:ros2_ws/src/driver/ros_robot_controller \
  python3 -m pytest -q ops/tests/test_full_session.py
```

A fake Docker host covers preflight/conflicts, startup order, readiness, duplicates, rollback, status states,
shutdown escalation and the RRC startup fence. It is not evidence of a live Pi run.
