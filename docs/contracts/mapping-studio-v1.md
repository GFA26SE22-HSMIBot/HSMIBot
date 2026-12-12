# Mapping Studio v1 (T06) — mode ownership, SLAM, map save/apply

Status: source contract (2026-11-10), offline-verified only. Approved design decisions:
a minimal Robot Mode Manager switches NAVIGATION ↔ MAPPING by reusing the existing bringup;
mapping drives motors only through the FULL safety chain (Backend TELEOP → Gateway lease →
velocity_smoother → collision_monitor → minimal_motor_bridge → RRC watchdog); Apply Map may
change the configured map only while idle, keeps saved maps immutable, keeps a rollback and
always forces a new localization verification. This is not a live-run approval.
Builds on navigation-ops-v1 (OPERATION / OPERATION_ACK channel and telemetry `localization`).

## 1. Robot architecture (source only)

- `hsmibot-robot.service` → `hsmibot-launch.sh` now selects the launch from the mode file
  `$HSMIBOT_MODE_DIR/mode` (default `/var/lib/hsmibot-mode`): `NAVIGATION` (default, also when the
  file is missing or invalid) → `hsmibot_full.launch.py`; `MAPPING` → `hsmibot_mapping.launch.py`.
- `hsmibot_mapping.launch.py`: stationary sensors/odometry + `slam_toolbox` (async mapping, existing
  `slam/config/slam.yaml`) + velocity_smoother + collision_monitor (same FULL remaps and params) +
  RRC + `minimal_motor_bridge`. No AMCL/map_server/Nav2 navigation, never the legacy
  `slam/launch/include/robot.launch.py` (legacy controller/joystick). Starting it never arms motion.
- Robot Mode Manager (`ops/robot_ops/mode_manager.py`, systemd `hsmibot-mode-manager.service`,
  same unprivileged user as `hsmibot-robot.service`, no sudo): processes only an allowlist of
  requests from `$HSMIBOT_MODE_DIR/requests/*.json` written by the Gateway (one at a time,
  ≤ 60 s old), restarts the ROS launch only through the existing `hsmibot-stop-launch.sh` (systemd
  `Restart=always` relaunches with the new mode), and writes `$HSMIBOT_MODE_DIR/status.json`
  atomically. It never executes request-supplied commands or paths.
- Maps: saved maps are written by the Gateway from the live `/map` into
  `$HSMIBOT_MODE_DIR/pending-maps/<name>.yaml|.pgm`; the Mode Manager validates them (YAML fields,
  trinary PGM, size, unique name) and moves them into the existing map directory
  `ros2_ws/src/slam/maps` read-only (0444), never overwriting. Saved YAML: `mode: trinary`, `negate: 0`,
  `occupied_thresh: 0.65`, `free_thresh: 0.196` (unexplored 205 pixels stay UNKNOWN; the existing official map
  keeps 0.25). Apply Map keeps
  `active-map.previous.json`, registers the new map hash-pinned in `active-map.json`, moves the
  START file aside (localization can only become READY again after a new Initial Pose saved as
  START and a confirmation) and restarts NAVIGATION and the Gateway container. Rollback restores
  the previous registry and that map's START backup. The FULL map pin is the registered active
  map (default still `map_apartment_20261104`), no longer a hard-coded constant.
- Save-as-START: when the Gateway cannot write START itself, `SET_INITIAL_POSE` with
  `saveAsStart:true` enqueues a `SAVE_START` host request; the Mode Manager validates it against
  the active map and writes START atomically (previous kept as `*.previous`).

## 2. OPERATION additions (topic `{prefix}/operations`, unchanged envelope)

| operation | params | allowed when |
| --- | --- | --- |
| `START_MAPPING` | `{}` or `{"driveMode":"MANUAL"\|"AUTO"}` | NAVIGATION, idle (`{}` = MANUAL) |
| `STOP_MAPPING` | `{}` | MAPPING, idle (unsaved map discarded; AUTO explorer stops first) |
| `SAVE_MAP` | `{"name": "<name>"}` | MAPPING, a `/map` received |
| `APPLY_MAP` | `{"name": "<name>"}` | idle; name in the Robot catalog |
| `ROLLBACK_MAP` | `{}` | idle; a previous registry exists |

`<name>` = `^[a-z][a-z0-9_]{2,47}$`. Idle = no journal step RECEIVED/IN_FLIGHT, no Nav2 goal,
no Teleop authority, no unresolved goal fault.

Accepted ACK codes (asynchronous; the outcome arrives in telemetry `mode`): `MODE_CHANGE_REQUESTED`,
`MAP_SAVE_REQUESTED`, `MAP_APPLY_REQUESTED`, `MAP_ROLLBACK_REQUESTED`,
`INITIAL_POSE_PUBLISHED_START_SAVE_REQUESTED`.
Rejections: `ROBOT_BUSY`, `GOAL_UNRESOLVED`, `MODE_MISMATCH`, `MODE_SWITCH_IN_PROGRESS`,
`MODE_MANAGER_UNAVAILABLE`, `MAP_NAME_INVALID`, `MAP_EXISTS`, `MAP_NOT_FOUND`, `MAP_NOT_READY`,
`NO_PREVIOUS_MAP`, plus the existing `INVALID_OPERATION`, `REQUEST_EXPIRED`, `NOT_READY`.

## 3. Telemetry `mode` (optional key)

```json
"mode": { "mode": "MAPPING", "state": "ACTIVE", "activeMap": "map_apartment_20261104",
          "previousMap": null, "maps": ["map_apartment_20261104", "home_20261110"],
          "lastRequestId": "3f0c2a8e-6b1d-4c1e-9a55-0d7f1d7f6a01", "lastResult": "MAP_SAVED",
          "driveMode": "AUTO", "ageMs": 800 }
```

- `mode` ∈ NAVIGATION, MAPPING; `state` ∈ ACTIVE, SWITCHING, FAILED; `activeMap` / `previousMap`
  map stems or null; `maps` ≤ 32 stems (`^[A-Za-z][A-Za-z0-9_-]{0,63}$`); `lastRequestId` UUID or
  null; `lastResult` `[A-Z0-9_]{1,80}` or null; `ageMs` 0..60000 (age of status.json).
- Optional `driveMode` ∈ AUTO, MANUAL, or null: only while MAPPING. AUTO runs a Gateway frontier
  explorer on the existing Teleop → `/full/cmd_vel_nav` safety chain and rejects human Teleop with
  `AUTO_MAPPING_ACTIVE`. MANUAL (or absent on older Robots) keeps supervised manual Teleop.
- Final results: `MODE_ACTIVE`, `MAP_SAVED`, `MAP_APPLIED`, `MAP_ROLLED_BACK`, `START_SAVED`, or
  failures `SWITCH_FAILED`, `MAP_INVALID`, `MAP_EXISTS`, `MAP_NOT_FOUND`, `NO_PREVIOUS_MAP`,
  `START_INVALID`, `REQUEST_EXPIRED`.
- Absent key: older Robot or no Mode Manager configured → treat as NAVIGATION.

## 4. Live map preview (Gateway → Backend HTTPS)

`POST /api/gateway/robots/{robotId}/mapping/preview` with `X-Robot-Gateway-Key`,
`Content-Type: image/x-portable-graymap`, body = binary PGM P5 8-bit (trinary: 0 occupied,
254 free, 205 unknown; row 0 = top = highest y), query `sequence` (long > 0), `resolution`,
`originX`, `originY` (metres), `width`, `height` (pixels, 1..2048, matching the PGM header).
Body ≤ 2048·2048 + 64 bytes (a full 2048 × 2048 raster plus its header). Sent only in MAPPING mode, at most every 2 s and only when `/map` changed.
204 on success; 401 `GATEWAY_UNAUTHORIZED`; 400 `MAPPING_PREVIEW_INVALID`; 409
`MAPPING_PREVIEW_STALE` for a sequence ≤ the stored one. Backend keeps only the latest preview
per Robot in memory.

`POST /api/gateway/robots/{robotId}/mapping/saved-maps/{name}` (same auth, same body/query as
preview) uploads the exact bundle written for `SAVE_MAP` so the user can promote it to the House
Map. Backend keeps the 3 most recent per Robot in memory.

## 5. Backend REST

| Method | Path | Role | Notes |
| --- | --- | --- | --- |
| GET | `/api/houses/{h}/robots/{r}/mapping/status` | member | telemetry `mode` + preview meta + mismatch with House Map |
| POST | `.../mapping/start` | OWNER | optional body `{"driveMode":"AUTO"\|"MANUAL"}` (default MANUAL); 409 `ROBOT_BUSY` / `TELEOP_ACTIVE`; AUTO locks human Teleop (`AUTO_MAPPING_ACTIVE`) while live `driveMode=AUTO` |
| POST | `.../mapping/stop` | OWNER | |
| POST | `.../mapping/save` `{name}` | OWNER | |
| GET | `.../mapping/preview` | member | `image/png`, `no-store`; 404 `MAPPING_PREVIEW_NOT_FOUND` |
| GET | `.../mapping/saved-maps` | member | names + meta of uploaded saved bundles |
| POST | `.../mapping/saved-maps/{name}/promote` | OWNER | replaces the House Map with that bundle (empty Zones/Endpoints) only if the current House Map can be deleted; else 409 `MAP_IN_USE` |
| POST | `.../maps/apply` `{name}` | OWNER | robot catalog name |
| POST | `.../maps/rollback` | OWNER | |

All POSTs return 202 `LocalizationRequestView`-shaped `{requestId, operation, status, code,
sentAt, observedAt}` (same registry and `GET .../localization/requests/{requestId}`).
Mode gating: Mission start, Direct Goal and Initial Pose/confirm are rejected with 409
`ROBOT_MODE_MAPPING` while telemetry reports `mode = MAPPING` or `state = SWITCHING`.
`GET /api/robots/{id}/status` and `/api/houses/{h}/robots/status` gain `mode` (telemetry fields +
`live`).

## 6. Required operator flow after Apply Map

1. Apply Map → Robot restarts NAVIGATION with the new map; START is moved aside, localization
   is UNVERIFIED and cannot be confirmed yet.
2. If the House Map in Backend is not the applied map, promote the saved bundle (or import it)
   so Direct Goal / Initial Pose map identity matches (else `MAP_MISMATCH`).
3. Initial Pose with "Save as START" → `START_SAVED` → Confirm localization.

## 7. Backend implementation notes (2026-11-10, offline)

- Gateway ingest also returns 403 `GATEWAY_ROBOT_MISMATCH` (robotId ≠ MQTT-configured Robot), 404
  `ROBOT_NOT_FOUND` and, for `saved-maps/{name}`, 400 `MAP_NAME_INVALID`. Query bounds: `resolution`
  (0, 10], `|originX|`, `|originY|` ≤ 1000. Re-uploading the identical saved bundle (same name,
  sequence and bytes) returns 204 so a Gateway retry is safe; otherwise sequence ≤ stored → 409.
- `stop`/`save` return 409 `ROBOT_MODE_NAVIGATION` only when live telemetry reports NAVIGATION;
  `apply`/`rollback` additionally require live NAVIGATION/not SWITCHING (409 `ROBOT_MODE_MAPPING`),
  and reject `MAP_NOT_FOUND` / `NO_PREVIOUS_MAP` only from a live catalog shorter than 32 names.
  `save` does not check Teleop (driving while mapping is expected).
- Promote returns 200 with the new `MapView`; 404 `SAVED_MAP_NOT_FOUND`; 409 `ROBOT_BUSY` when any
  Robot of the House has a QUEUED/executing Mission. The old Map is deleted with the existing
  `DELETE /api/maps/{id}` rules, so in practice its Zones/Endpoints/Groups must be removed and the
  Robot detached first; delete + import share one transaction and old files go only after commit.
