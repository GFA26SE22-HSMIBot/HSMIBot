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
├── restarts.json                 host user, 0644  manager-caused launch restarts (last 600 s; Multi-Map)
├── processed.json                host user, 0644  executed request IDs + final result (last 256; Multi-Map)
├── requests/                     uid 10001 : host group, 0770  Gateway writes, Mode Manager deletes
│   └── <requestId>.json          {"schema_version":1,"request_id","operation","params","created_at"}
└── pending-maps/                 uid 10001 : host group, 0770
    └── <name>.pgm / <name>.yaml  written by the Gateway for SAVE_MAP, deleted after processing
ros2_ws/src/slam/maps/<name>.*    saved maps, 0444, never overwritten (hard-link create)
ros2_ws/src/navigation/config/
├── active-map.json               registry (0644); active-map.previous.json = rollback
├── start-pose.json               START; start-pose.json.previous; start-pose.json.<mapstem>.bak
```

`status.json`: `{"mode","state","activeMap","activeMapSha256","previousMap","maps","lastRequestId","lastResult",
"updatedAt"}` (`updatedAt` epoch seconds; `activeMapSha256` added by Multi-Map, see below). Request operations:
`START_MAPPING`, `STOP_MAPPING`, `SAVE_MAP {name}`, `APPLY_MAP {name, imageSha256}` (Multi-Map; was `{name}`),
`ROLLBACK_MAP`, `SAVE_START {x,y,yaw}`. Requests older than 60 s (or > 5 s in the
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

- Extra `lastResult` codes (allowed by `[A-Z0-9_]{1,80}`): `REQUEST_INVALID`, `MODE_MISMATCH` (host-side double
  check) and `STORAGE_ERROR` (unexpected filesystem error). T06 answered `MAP_ALREADY_ACTIVE` for an APPLY of the
  active map; since Multi-Map that is `MAP_APPLIED` without any restart (see below).
- Telemetry `mode` is `null` when `status.json` is unreadable/invalid **or older than 60 s** (`ageMs` is bounded
  0..60000 by the contract); otherwise values are reported with `ageMs` even when stale (> 10 s).
- The Robot accepts `APPLY_MAP`/`ROLLBACK_MAP` in MAPPING too (it returns to NAVIGATION); the Backend is stricter.
- Upload bodies above 2048·2048 + 64 bytes are skipped (contract section 4); a full 2048 × 2048 grid fits.

## Known limitations / open items

- **Unexplored space stays UNKNOWN in saved maps.** Maps saved by Mapping Studio use `free_thresh 0.196`
  (decision 2026-11-10): Nav2 Humble's trinary loader computes `1 - 205/255 = 0.19607 > 0.196`, so the 205
  (unexplored) pixels load as UNKNOWN, not FREE, and `start_pose.validate_map_point` agrees. The existing official
  map keeps its `free_thresh 0.25` (205 = FREE), unchanged by this work.
- ~~The attended `scripts/robot-up --approve-live` preflight still expects `map_apartment_20261104`~~ — resolved by
  Multi-Map: it pins the hash-verified registered map.
- `hsmibot-robot.service` has `StartLimitBurst=5` per 600 s: since Multi-Map the Mode Manager refuses a switch
  that would exceed it (`MODE_SWITCH_RATE_LIMITED`); starts systemd makes on its own (a crashing launch) can still
  leave the service failed (`SWITCH_FAILED`); recover with `sudo systemctl reset-failed hsmibot-robot.service` +
  `robot-up`.
- ACTIVE means "the expected launch process is running", not that SLAM/TF/motor chain are healthy; the
  Gateway graph checks are the admission authority.
- Mapping launch timings (14 s / 20 s), slam_toolbox CPU on the Pi 5, collision monitor behaviour while SLAM
  relocalizes and the whole Teleop-while-mapping chain are **unverified on hardware**.
- `active-map.json` is tracked in Git: after Apply Map the Pi checkout shows it modified; resolve before `git pull`.

## Multi-Map per House (2026-11-10, source only)

Contract: [multi-map-v1](contracts/multi-map-v1.md) section 4 (verbatim Backend copy). Runbook:
[ops/bringup/README.md — Multi-Map per House](../ops/bringup/README.md#multi-map-per-house). Offline tests:
`ops/tests/test_mode_manager.py` (`MultiMapTests`), `robot_mqtt_gateway/test/test_multimap.py`,
`ops/tests/test_full_session.py` (`RegisteredMapAndReadinessTests`), `ops/tests/test_full_bringup.py`,
`ops/tests/test_navigation_tuning.py` (`UnknownSpaceTests`).

| Piece | Behaviour |
| --- | --- |
| `APPLY_MAP` | `params {name, imageSha256}`; `name` any catalog stem `^[A-Za-z][A-Za-z0-9_-]{0,63}$` (imported maps too), `imageSha256` 64 lower-case hex. Gateway (`mapping.catalog_image_sha256`) and Mode Manager (`_check_catalog_map`) both compare the SHA-256 of the PGM the YAML names: `MAP_HASH_MISMATCH`. The host request carries the same params. |
| Already active | the verified active map in NAVIGATION/ACTIVE → `MAP_APPLIED`, no restart, START kept (so a House activating the map the Robot already runs can be confirmed); from MAPPING/FAILED it relaunches NAVIGATION (1 restart). |
| `activeMapSha256` | `status.json` and telemetry `mode`: the registry `image_sha256` of the hash-verified active map, else `null`. The Gateway still reads a T06 `status.json` without it (reported as `null`). |
| Start limit | `restarts.json` keeps the wall-clock times of manager-caused restarts; budget 4 per 600 s (5-start burst minus the service's own start). Switch/Stop/Rollback need 1, APPLY_MAP 2. Refused before anything stops: `MODE_SWITCH_RATE_LIMITED`. A clock that jumps back keeps entries counted. |
| Failed apply | registry/previous/START restored exactly; if the launch had already been stopped, relaunch the old map → `MAP_APPLY_FAILED_ROLLED_BACK` with `ACTIVE` (observed) or `FAILED` (not observed). Files that cannot be restored → `SWITCH_FAILED`, `FAILED` (`STORAGE_ERROR` when nothing had been stopped yet). Never `MAP_APPLIED`. |
| Once per request | `processed.json` (last 256 IDs + final result, `null` while pending). A duplicate file is never executed; it re-reports the recorded result (`REQUEST_DUPLICATE` when the switch outcome was lost to a Mode Manager restart). |
| Ownership | No House/Map ID on the Robot or in `APPLY_MAP` (extra keys are `INVALID_OPERATION`); only `APPLY_MAP` (Backend) or `robot-map register` (operator) change the registry; nothing dispatches a Mission or goal after a change. |
| Saved maps / UNKNOWN | `free_thresh 0.196`, planner `allow_unknown: false`, admission refuses UNKNOWN/OCCUPIED goals and PATROL legs; details in [navigation-tuning-t04.md](navigation-tuning-t04.md) section 6. |

Deviations: `MAP_ALREADY_ACTIVE` is replaced by `MAP_APPLIED` (above); new result codes `MAP_HASH_MISMATCH`,
`MODE_SWITCH_RATE_LIMITED`, `MAP_APPLY_FAILED_ROLLED_BACK`, `REQUEST_DUPLICATE`. No `switchesAllowed` pre-check
field: a rate-limited request is ACKed `MAP_APPLY_REQUESTED` and its final result arrives in telemetry.
Unverified on hardware: relaunch timings, a real systemd start-limit hit, the rollback relaunch, Gateway restart
during APPLY_MAP, and planning behaviour on a real saved map.
