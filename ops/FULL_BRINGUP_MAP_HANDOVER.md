# GFA26SE22-HSMIBot — single deployment map & non-motion ROS launch

## Scope and evidence

This patch is **not** an authorization to run motors, dispatch Nav2 goals, disable geofence checks,
or claim `FULL_READY`. It preserves the current SB-01 offline-only robot-up/status/down CLI.
Its new ROS launch files are source-prepared and tested offline (Python syntax and safety
review); they have NOT been executed on Raspberry Pi or with real Backend authentication.

Hardware E2E evidence from the operator's October 20 session: LiDAR, static TF,
RF2O `/odom_rf2o`, robot_localization EKF `/odom`, dynamic TF `odom -> base_footprint`,
Aurora930 RGB/depth, Arduino MQ2/MQ135/DHT22, WonderEcho preset speech,
SCRFD face detection and MobileFaceNet inference. Navigation on the new map, real
Backend control, safe RRC startup and motion authorization remain **unverified**.

## Selected map (2026-10-23)

- The committed `map_classroom_3_20261023.yaml` is selected, with the unchanged
  relative image `map_classroom_3_20261023.pgm`. Old maps, including
  `map_classroom_2`, remain available for deliberate rollback.
- The **only** registry is `ros2_ws/src/navigation/config/active-map.json`.
  It was moved from `ops/config/active-map.json` into the existing workspace bind
  so the host CLI and ROS launch read the same selection; there is no copied registry,
  extra mount or environment override. Registration pins both files' SHA256.
- Host `ros2_ws` maps to `/home/ubuntu/ros2_ws` in the ROS container. Both assets
  therefore resolve under `/home/ubuntu/ros2_ws/src/slam/maps/`, and the registry
  resolves under `/home/ubuntu/ros2_ws/src/navigation/config/`. `slam/setup.py`
  includes both maps in package data and `navigation/setup.py` includes the registry;
  this launch uses the existing source paths, avoiding stale installed map copies.
  On 2026-10-23, read-only `docker inspect` confirmed this checkout's workspace
  bind in the already running container. Docker's archive API (`docker cp` to a
  temporary directory) read the runtime YAML, PGM and registry; their SHA256
  matched the checkout exactly. No container was started, no process was executed
  inside it, and no ROS/hardware command was run. The maps are mode 0644 and the
  registry is readable by the container's existing UID 1000 workspace owner.
- FULL `robot-up` and `robot-status` show the verified selection on the
  localization row (`map_selection` in JSON). A missing or changed map blocks
  that row. Registration alone never makes localization or FULL READY.
  MINIMAL does not inspect the registry or initialize Nav2.
- For a later scan, place `<new-map-name>.yaml` and its referenced `.pgm`/`.png`
  in `ros2_ws/src/slam/maps/`, preserving their relative image reference.
- On Raspberry Pi Host, from the repository root:

      ./scripts/robot-map status
      ./scripts/robot-map register <new-map-name>.yaml --replace
      ./scripts/robot-map status
      ./scripts/robot-map nav-args

- Registration pins SHA256 of **both** YAML and image. Missing, replaced or edited files
  cause BLOCKED until explicitly re-registered using `--replace`. There is no fallback
  to `map_01`, `map_classroom_2` or any other legacy map.
- The map must match the *current* physical environment for AMCL. Registering a map
  does not prove localization, geofence or emergency stop.
- Occupancy boundaries do not define the operating geofence. World Model zones,
  UNKNOWN versus OUTSIDE, and all motion/Backend gates remain unchanged.

## Offline-prepared ROS launch composition

`ros2_ws/src/bringup/launch/hsmibot_stationary.launch.py`:

- static TF `base_footprint -> base_link -> lidar_frame` from the checked URDF;
- SLLidar A1 `/dev/ttyUSB0` (`/scan_raw`);
- Aurora930 RGB + depth;
- RF2O to `/odom_rf2o`, no RF2O TF; EKF from copied/converted params to `/odom`
  and `odom -> base_footprint`;
- vision_worker (person, SCRFD and MobileFaceNet; experimental identity decisions off).

NO RRC, no Agent, no Gateway, no motor controller, no Nav2 goal, no map, no legacy
`navigation.launch.py`. Camera/LiDAR USB and AI resources must be exclusive. For
FULL integration, replace static TF with checked robot_description publisher and
supervise singleton processes and shutdown. Arduino, WonderEcho and media are
on-demand in the existing Agent and are NOT polled by this stationary launch.

`ros2_ws/src/navigation/launch/hsmibot_registered_map.launch.py`:

- with no arguments, reads the shared registry and verifies the selected map;
- explicit overrides require complete `map_yaml`, `map_yaml_sha256`,
  `map_image_sha256` arguments together; partial overrides fail closed;
- validates local YAML and image against the requested hashes before creating nodes;
- includes Nav2 map_server/AMCL/controller/planner/behavior components from the
  existing source **without launching the legacy base/RRC path**;
- passes the selected absolute YAML as `map` into `include/bringup.launch.py`,
  then `include/localization.launch.py`, which overrides `map_server.yaml_filename`
  beside the existing AMCL component. There is one map_server/AMCL include.
- `autostart=false` is passed explicitly to localization and navigation. Lifecycle
  nodes are initially unconfigured, NOT active/ready; the map_server will load
  occupancy data when explicitly configured during a controlled session.
- Legacy `navigation.launch.py`/`map_01` defaults are outside this FULL path;
  do not launch that legacy base/RRC composition alongside it.
- `robot-map nav-args` still supplies verified explicit overrides. Never choose
  an old map just to make AMCL show a pose.

## Controlled verification commands (prepared, NOT executed)

From the Pi repository root, offline selection review (FULL/MINIMAL return 2):

```bash
./scripts/robot-map status
./scripts/robot-map nav-args
./scripts/robot-up --json
./scripts/robot-up --minimal --json
```

Inspect the existing container without starting it. Confirm the workspace bind
source is **this checkout's** `ros2_ws`, not another deployment:

```bash
docker inspect --format '{{.State.Status}} {{json .Mounts}}' gfa26se22-hsmibot-ros
```

Only in an already running, separately approved, operator-attended container:
verify the actual files and hashes. This does not start ROS nodes or hardware.

```bash
docker exec gfa26se22-hsmibot-ros python3 -B -c 'import hashlib,json,pathlib,yaml; w=pathlib.Path("/home/ubuntu/ros2_ws/src"); r=json.loads((w/"navigation/config/active-map.json").read_text())["active_map"]; p=w/"slam/maps"/r["map_name"]; m=yaml.safe_load(p.read_bytes()); i=p.parent/m["image"]; assert p.name=="map_classroom_3_20261023.yaml"; assert i.name==r["image_name"]; assert hashlib.sha256(p.read_bytes()).hexdigest()==r["yaml_sha256"]; assert hashlib.sha256(i.read_bytes()).hexdigest()==r["image_sha256"]; print("RUNTIME_MAP_FILES_MATCH",p,i)'
```

`./scripts/robot-up` remains a blocked plan, so a live FULL verification command
does not yet exist. After the remaining FULL safety gates below are implemented
and accepted, the controlled product entrypoint remains `./scripts/robot-up`.
Do not interpret its current plan output as a launched or localized robot.

For a separately authorized **map-only process smoke test**, physically immobilize
the robot, retain the independent E-stop, and confirm no existing Nav2/RRC/base
or other command producers share its ROS graph. In a foreground terminal:

```bash
docker exec -e need_compile=False gfa26se22-hsmibot-ros bash --noprofile --norc -c 'source /opt/ros/humble/setup.bash && source /home/ubuntu/ros2_ws/install/setup.bash && exec ros2 launch /home/ubuntu/ros2_ws/src/navigation/launch/hsmibot_registered_map.launch.py'
```

In a second terminal, observe the map selection and disabled autostart; configure
**only** map_server to exercise map loading while navigation/AMCL stay unconfigured:

```bash
docker exec gfa26se22-hsmibot-ros bash --noprofile --norc -c 'source /opt/ros/humble/setup.bash && ros2 param get /map_server yaml_filename && ros2 param get /lifecycle_manager_localization autostart && ros2 param get /lifecycle_manager_navigation autostart && ros2 lifecycle get /map_server'
docker exec gfa26se22-hsmibot-ros bash --noprofile --norc -c 'source /opt/ros/humble/setup.bash && ros2 lifecycle set /map_server configure && ros2 lifecycle get /map_server'
```

Expect the new absolute YAML path, both autostart values `false`, then
map_server `inactive` after successful configuration. Check foreground logs for
the new YAML/PGM and any loading error. Do not activate navigation, send goals,
publish `/cmd_vel` or claim FULL_READY. End the foreground launch with Ctrl+C.
This optional smoke test is not FULL or Backend acceptance.

## Offline regression

```bash
PYTHONPATH=ops python3 -B -m unittest discover -s ops/tests -v
```

The added tests execute the include/parameter chain with ROS API doubles, verify
YAML/image hashes and package data, reject missing/tampered inputs and partial
overrides, and verify MINIMAL does not read the map registry or start runtime.
They do not run Docker, ROS or hardware.

2026-10-23 result: **446 tests passed**, including seven new map-default tests.
Python 3.10 syntax parsing and `git diff --check` also passed. Every tracked file
under `ros2_ws/src/slam/maps/` matched pre-change HEAD byte for byte. This is
offline regression and file-access evidence, not live FULL/Nav2/Backend readiness.

## Remaining work before replacing `./scripts/robot-up` with LIVE FULL

1. Controlled Pi ROS launch smoke test, with operator approval and physical E-stop.
2. Prevent duplicate subscribers/publishers, validate bounded stop and restart.
3. Finish production Gateway WSS auth, DDS and persisted state enrollment; Mock Backend
   WAIT-only success must NOT be treated as production Backend readiness.
4. Validate RRC startup, exclusive Backend motion authority, loss-of-comms behavior,
   emergency stop and independently defined geofence with the new occupancy map.
5. Integrate supervised start/status/down only after tested prerequisites; use NO-GO
   when any critical subsystem is not ready.

Only one root Git repository. Never alter untracked `tructure\"` or the legacy maps.

## STAGE-2: operator-attended stationary live manager (incremental patch)

`./scripts/robot-stationary` is **separate** from `robot-up`, which retains the
SB-01 fail-closed behavior. It is NOT FULL, Nav2, Backend/Agent or motion readiness.
The manager owns a fresh, stopped `gfa26se22-hsmibot-ros` container; it refuses
an already-running container or known legacy/Gateway collisions. It starts only
`hsmibot_stationary.launch.py` (LiDAR, static TF, RF2O, EKF, Aurora930 RGB/depth,
vision worker) and probes seven ROS topics before reporting
`STATIONARY_LIVE_PROBES=PASS`. Sensor and AI processes are **not** the
Robot Agent; WonderEcho/Arduino are passive/on-demand adapters and not opened
by this launch. There is NO process-level Backend/Gateway/WSS readiness.

This manager has only offline Python tests; do not claim that its Docker/ROS
launch or stop behavior is Pi-tested until a supervised live session finishes.
There is deliberately no auto-boot, auto-restart, controller launch, Nav2
activation, self-issued goal or privileged Backend switch.

**Operator-authorized staging smoke test** (not for unattended operation):

    ./scripts/robot-stationary status
    ./scripts/robot-stationary up --allow-non-motion-hardware

`up` remains in the foreground. In a separate Pi terminal:

    ./scripts/robot-stationary status
    ./scripts/robot-stationary down

`down` sends SIGTERM to the exact validated manager PID; only that manager may
stop its owned container. The log is in `/tmp/hsmibot-stationary-<uid>/stationary.log`.
If cleanup prints `CLEANUP_UNVERIFIED`, **inspect** container and process state
manually before retrying; never delete ownership state or blindly stop shared
runtime without checking what is running. CLI `status` never claims FULL_READY.

Before live hardware test, ensure robot is physically immobilized, no existing
services control RRC, USB ownership is exclusive, and the operator is present.
The LiDAR rotor is active. Keyboard/BE movement must remain disallowed. Test
on Pi only after reviewing the exact stationary launch and approving the
non-motion hardware session. Confirm bounded shutdown via status/ps/Docker.

**Remaining before FULL**: production authenticated Gateway and Agent lifecycle,
non-motion command admission, camera stream readiness, RRC initialization
fencing/stop behavior, geofence/pose validation on Wednesday's new map,
Nav2 activation after sensor-health gates, and independent emergency stop.

## STAGE-3A: optional WAIT-only Robot Agent in stationary-owned session

After Stage-2 live sensor + vision startup and Ctrl+C shutdown passed on Pi,
`robot-stationary` can optionally start the reviewed **source** WAIT-only Agent:

    ./scripts/robot-stationary up --allow-non-motion-hardware --with-wait-only-agent

The flag is opt-in and retains the old Stage-2 default unchanged. The new child
is started with a source-first `PYTHONPATH` and `python3 -B -c "from robot_agent.wait_only_test_node import main; main()"`
in the same ROS container and DDS domain 78. The module defines main() but
does not call it when invoked via `python3 -m`; using -m exits 0 without a node.
It does not use the standard Robot Agent executable (which constructs hardware
adapters), and it cannot accept navigation, voice, sensor read or arbitrary WAIT.
It only permits `CONDITION / WAIT` for exactly one second, as enforced in the
previously independently validated Agent code. The new readiness probe observes
all four request/result/cancel topic names from `/robot_agent_wait_only_test`;
it does **not** manufacture or dispatch any command. The child is owned by the
foreground manager and is shut down with the stationary launch.

Output `WAIT_ONLY_AGENT_GRAPH=PASS` means ROS graph wiring only, **not** Gateway,
Backend, authentication, completed StepResult, full Agent or motion readiness.
No Gateway container is launched, no device for RRC is opened, and no Nav2 goal
or automatic restart is enabled. A fresh, trusted Gateway staging deployment
would require its own reviewed authorization, TLS credentials and durable state;
never reuse old mock evidence as proof of production integration.

Run offline tests first, then only an operator-attended live session; check
`./scripts/robot-stationary status` and end via Ctrl+C or a separately executed
`./scripts/robot-stationary down`. No file under `ros2_ws/src/robot_agent` was
modified by this Stage-3A patch. This is NOT yet FULL bringup.
