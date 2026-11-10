# T06 Mapping Studio — Robot design and implementation (2026-11-10)

Status: **implemented (source only, offline-verified).** No ROS, Docker, broker, systemd, Pi or hardware
run was performed. Nothing here is a live-run, motion or map-change approval. Wire contract:
[mapping-studio-v1](contracts/mapping-studio-v1.md) (verbatim Backend copy). Deployment and the operator
runbook: [ops/bringup/README.md — Mapping Studio](../ops/bringup/README.md#mapping-studio-t06).

## Verified source facts (before this work)

- SLAM existed only as the legacy `slam/launch/slam.launch.py`, which includes `launch/include/robot.launch.py`
  (legacy `controller`, `odom_publisher`, joystick, init pose). Those nodes drive the motors without
  `minimal_motor_bridge`, `NavigationGate`, the execution lease or `collision_monitor`; FULL forbids them.
- `slam/slam/map_save.py` calls `map_saver_cli -f map_01` through `os.system` (not used by this work).
- FULL accepted only `OFFICIAL_MAP = map_apartment_20261104.yaml` in `start_pose.configured_start`,
  `configuration.LocalMap` and `hsmibot_registered_map.launch.py`.
- The Gateway container mounts `navigation/config` and `slam/maps` read-only and has no systemd access.

## Approved decisions

1. A minimal Robot Mode Manager switches NAVIGATION ↔ MAPPING by reusing the existing bringup.
2. Mapping drives the motors only through the FULL chain: Backend TELEOP → Gateway lease →
   velocity_smoother → collision_monitor → minimal_motor_bridge → RRC watchdog. Never the legacy path.
3. Apply Map may change the configured map only while idle; saved maps are immutable; a rollback is kept;
   a new localization verification is mandatory afterwards.

## What was implemented

| Piece | Source |
| --- | --- |
| Launch selection: exactly `MAPPING` in `$HSMIBOT_MODE_DIR/mode` (default `/var/lib/hsmibot-mode`) selects the mapping launch; missing/invalid/symlink → FULL | `ops/bringup/common.sh` (`mode_launch`), `hsmibot-launch.sh` |
| MAPPING launch: stationary sensors/odometry (camera/vision off by default), `slam_toolbox` async via `slam_base.launch.py` (`async_mode:=true`, `slam.yaml`, `/scan_raw`), standalone `velocity_smoother` + `collision_monitor` with the FULL remaps and `nav2_params.yaml` + `lifecycle_manager_mapping` (autostart), and FULL's own `motor_chain()` (RRC + bridge, same locks/env/exit handling) | `bringup/launch/hsmibot_mapping.launch.py`, `hsmibot_full.launch.py` (`motor_chain`) |
| Robot Mode Manager (host, same user as `hsmibot-robot.service`, `NoNewPrivileges`) | `ops/robot_ops/mode_manager.py`, `ops/bringup/systemd/hsmibot-mode-manager.service`, `install.sh` |
| Read-only launch probe; `hsmibot-containers.sh restart-gateway`; mode dir mounts; stop script reaps mapping children | `ops/bringup/hsmibot-launch-probe.sh`, `hsmibot-containers.sh`, `hsmibot-stop-launch.sh` |
| Map pin = hash-verified registered map (name must match `active_map.NAME_RE`); `OFFICIAL_MAP` stays the repository default; FULL refuses an explicit map override | `robot_agent/start_pose.py`, `robot_agent/configuration.py`, `navigation/launch/hsmibot_registered_map.launch.py` |
| Gateway operations, mode awareness, mapping graph, Teleop selection, SAVE_MAP bundle, preview/saved upload, SAVE_START fallback | `robot_mqtt_gateway/mapping.py`, `full_protocol.py`, `full_engine.py`, `full_ros.py`, `full_runtime.py` |
| TELEMETRY `mode` | `robot_mqtt_gateway/telemetry.py` (`mode_status_path`) |
| Schema (both copies), snapshot, MQTT v2 notes | `docs/contracts/mqtt-v2/*`, packaged schema |

### Files and ownership on the Pi

```
/var/lib/hsmibot-mode/            host user, 0755
├── mode                          host user, 0644  "NAVIGATION\n" | "MAPPING\n" (Mode Manager only)
├── status.json                   host user, 0644  Mode Manager heartbeat (3 s)
├── requests/                     uid 10001 : host group, 0770  Gateway writes, Mode Manager deletes
│   └── <requestId>.json          {"schema_version":1,"request_id","operation","params","created_at"}
└── pending-maps/                 uid 10001 : host group, 0770
    └── <name>.pgm / <name>.yaml  written by the Gateway for SAVE_MAP, deleted after processing
ros2_ws/src/slam/maps/<name>.*    saved maps, 0444, never overwritten (hard-link create)
ros2_ws/src/navigation/config/
├── active-map.json               registry (0644); active-map.previous.json = rollback
├── start-pose.json               START; start-pose.json.previous; start-pose.json.<mapstem>.bak
```

`status.json`: `{"mode","state","activeMap","previousMap","maps","lastRequestId","lastResult","updatedAt"}`
(`updatedAt` epoch seconds). Request operations: `START_MAPPING`, `STOP_MAPPING`, `SAVE_MAP {name}`,
`APPLY_MAP {name}`, `ROLLBACK_MAP`, `SAVE_START {x,y,yaw}`. Requests older than 60 s (or > 5 s in the
future) → `REQUEST_EXPIRED`; any other shape (including a file name that is not the request ID) →
`REQUEST_INVALID`. While a switch is pending `lastResult` is `null`; it becomes `MODE_ACTIVE`,
`MAP_APPLIED` or `MAP_ROLLED_BACK` when the probe sees a *new* launch PID running the expected launch file,
or `SWITCH_FAILED` after 240 s or a failing restart script.

### Safety properties kept

- Default without a mode file or Mode Manager: FULL navigation exactly as before (tests assert it).
- Starting MAPPING never arms motion: the bridge starts READY_IDLE; motion needs an admitted Backend Teleop
  sample, the 0.25 s Gateway lease, the smoother, the collision monitor and the RRC watchdog, all unchanged.
- In MAPPING `FullRos.ready()` is false (no Mission/Direct Goal/PATROL dispatch), `SET_INITIAL_POSE` /
  `CONFIRM_LOCALIZATION` answer `MODE_MISMATCH`, and Teleop requires `mapping_graph_ready()`: exactly one each of
  `slam_toolbox`, `velocity_smoother`, `collision_monitor`, `minimal_motor_bridge`, `ros_robot_controller`,
  `robot_mqtt_gateway_full`; none of `amcl`, `map_server`, `bt_navigator`, `controller_server`, `planner_server`,
  `behavior_server` or the legacy nodes; single owners of `/full/execution_lease`, `/full/cmd_vel_nav` (Gateway
  only), `/full/cmd_vel_smoothed`, `/full/cmd_vel_safe`, `/full/set_motor`, `/full/motor_status`; fresh, unfaulted
  motor status. In NAVIGATION the mapping graph never qualifies and vice versa.
- An invalid `status.json` fails closed for navigation (not ready); a missing one is today's behavior.
- The Gateway can only request: the mode file, the map catalog and the registry are host-owned.
- The Mode Manager runs only `hsmibot-stop-launch.sh`, `hsmibot-containers.sh restart-gateway` and the
  read-only probe (fixed repository paths); request data never reaches an argv.
- Apply Map moves START aside, so `START_POSE_UNCONFIGURED`; every restart drops the in-memory confirmation.

## Deviations and additions (wire shapes unchanged)

- Extra `lastResult` codes (allowed by `[A-Z0-9_]{1,80}`): `REQUEST_INVALID`, `MAP_ALREADY_ACTIVE` (APPLY of the
  active map is a no-op instead of moving START aside), `MODE_MISMATCH` (host-side double check) and
  `STORAGE_ERROR` (unexpected filesystem error).
- Telemetry `mode` is `null` when `status.json` is unreadable/invalid **or older than 60 s** (`ageMs` is bounded
  0..60000 by the contract); otherwise values are reported with `ageMs` even when stale (> 10 s).
- The Robot accepts `APPLY_MAP`/`ROLLBACK_MAP` in MAPPING too (it returns to NAVIGATION); the Backend is stricter.
- Upload bodies above 2048·2048 + 64 bytes are skipped (contract section 4); a full 2048 × 2048 grid fits.

## Known limitations / open items

- **205 = FREE with `free_thresh 0.25`.** Saved maps follow the specified map_saver YAML (`free_thresh 0.25`)
  and the existing official map. Nav2 Humble's trinary loader computes `1 - 205/255 = 0.196 < 0.25`, so
  UNKNOWN pixels load as FREE (and `start_pose.validate_map_point` agrees). This is pre-existing for the official
  map; a `free_thresh` of 0.196 would keep 205 UNKNOWN. Needs a separate decision before relying on saved maps
  for navigation goals near unexplored space.
- The attended `scripts/robot-up --approve-live` preflight (`full_probe`) still expects
  `map_apartment_20261104`; after Apply Map use the boot path (`robot-up`) or update that CLI separately.
- `hsmibot-robot.service` has `StartLimitBurst=5` per 600 s: more than ~4 switches in 10 minutes leaves the
  service failed (`SWITCH_FAILED`); recover with `sudo systemctl reset-failed hsmibot-robot.service` + `robot-up`.
- ACTIVE means "the expected launch process is running", not that SLAM/TF/motor chain are healthy; the
  Gateway graph checks are the admission authority.
- Mapping launch timings (14 s / 20 s), slam_toolbox CPU on the Pi 5, collision monitor behaviour while SLAM
  relocalizes and the whole Teleop-while-mapping chain are **unverified on hardware**.
- `active-map.json` is tracked in Git: after Apply Map the Pi checkout shows it modified; resolve before `git pull`.
