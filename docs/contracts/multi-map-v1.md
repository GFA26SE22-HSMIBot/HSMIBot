# Multi-Map per House v1 — House → N Maps, Robot belongs to the House

Status: source contract (2026-11-10), offline-verified only. Builds on navigation-ops-v1 and
mapping-studio-v1. Not a live-run approval.

## 1. Ownership model

```
House 1 ──< Map (house_id, map_id, robot_map_key, image_sha256, status)
House 1 ── active_map_id ──> Map (same house)      House 1 ── previous_active_map_id ──> Map
Map   1 ──< Zone / Endpoint / EndpointGroup (map_id); Group members only from the same map (existing FKs)
House 1 ──< Robot (house_id)                       — no Robot→Map/Zone ownership
House 1 ──< Workflow (house_id, map_id nullable)    — a NAVIGATE workflow is bound to one Map
```

- `uq_map_house` is replaced by `UNIQUE(house_id, robot_map_key)` and `UNIQUE(house_id, map_id)`.
- `house.active_map_id` / `previous_active_map_id` reference `map(house_id, map_id)` (composite FK:
  the active map always belongs to the same House).
- `robot.current_map_id` / `current_zone_id` are legacy: no longer mapped or written by the
  application; the migration moves a verified `current_map_id` into `house.active_map_id` and then
  clears it so a Map can be deleted without a Robot FK. No Robot is reassigned when maps change.
- `map.image_sha256`: SHA-256 (lowercase hex) of the stored PGM bytes of the imported/registered
  bundle — the identity the Robot verifies.
- `workflow.map_id`: the Map whose Endpoints/Zones the workflow uses. MOVE_TO_POINT and
  PATROL_ZONE resolve keys only on that Map. Workflows without NAVIGATE steps may keep null.

## 2. Migration V63 (additive, data-preserving)

1. Drop `uq_map_house`; add the two uniques above (existing data has ≤ 1 map per House).
2. Add `map.image_sha256` (nullable; filled for existing rows only if the application can compute
   it from storage on first read — never guessed in SQL).
3. Add `house.active_map_id`, `house.previous_active_map_id` with composite FKs.
4. Initial Active Map, only when verified: the House has exactly one Map, its status is READY, and
   no Robot of that House points `current_map_id` at a different Map. Otherwise null (FE asks the
   owner to activate one).
5. `robot.current_map_id` set to null only where it equals the House's new `active_map_id`.
   `current_zone_id` untouched (legacy, unmapped).
6. Add `workflow.map_id` with composite FK `(house_id, map_id) → map(house_id, map_id)`; set it to
   the House's single existing Map where the House has exactly one Map; else null.
7. No row is deleted. V62 is unchanged. `deploy/migration-policy.json` gains V63.

## 3. Backend REST

| Method | Path | Role | Notes |
| --- | --- | --- | --- |
| GET | `/api/houses/{h}/maps` | member | all Maps of the House, each `MapView` + `active`, `previousActive`, counts of zones/endpoints/groups |
| GET | `/api/houses/{h}/maps/active` | member | 404 `ACTIVE_MAP_NOT_SET` |
| POST | `/api/houses/{h}/map/import` | OWNER | now **adds** a Map (never replaces); 409 `MAP_KEY_EXISTS` for a duplicate robotMapKey in the House |
| GET | `/api/houses/{h}/map` | member | legacy discovery: returns the Active Map (else the only Map), unchanged shape |
| POST | `/api/houses/{h}/maps/{mapId}/activate` | OWNER | Apply: safety gates below, sends `APPLY_MAP {name, imageSha256}`; 202 request view |
| POST | `/api/houses/{h}/maps/rollback` | OWNER | activates `previous_active_map_id` through the same path |
| GET | `/api/houses/{h}/maps/activation` | member | `{activeMapId, previousActiveMapId, pending: {mapId, requestId, status, code, sentAt}|null, robotActiveMap, robotActiveMapSha256, consistent}` |
| POST | `.../robots/{r}/mapping/saved-maps/{name}/register` | OWNER | registers a saved bundle as a **new** Map of the House (never deletes; replaces T06 `promote`) |
| DELETE | `/api/maps/{mapId}` | OWNER | refused for the Active Map (409 `MAP_ACTIVE`); existing dependency rules stay (`MAP_IN_USE`), never cascades |

"Select a Map for viewing/editing" is FE state only: the existing map-scoped APIs
(`/api/maps/{mapId}/...` zones, endpoints, endpoint-groups, image) already filter by Map and check
the Map's House. Selecting never changes the Active Map.

Activation safety gates (409 unless noted): `ROBOT_BUSY` (any Mission QUEUED/executing, incl.
Direct Goal; also RECONCILING = goal UNKNOWN), `TELEOP_ACTIVE`, `ROBOT_MODE_MAPPING` (mode MAPPING
or SWITCHING), `MAP_NOT_READY` (status not READY), `MAP_HASH_UNKNOWN` (no image_sha256),
`MAP_ALREADY_ACTIVE`, `ACTIVATION_PENDING`, 503 `ROBOT_OPERATION_UNAVAILABLE`. The Robot repeats
its own idle/UNKNOWN-goal checks.

Confirmation: `house.active_map_id` changes only when telemetry `mode` reports
`lastRequestId == requestId`, `lastResult == MAP_APPLIED`, `activeMap == robotMapKey` and
`activeMapSha256 == image_sha256` (then `previous_active_map_id` = old active). Any failure code or
no confirmation within 300 s (longer than the Robot's 240 s relaunch bound) leaves the Active Map unchanged (pending → FAILED/EXPIRED).

Runtime map identity: Mission start, Direct Goal and Initial Pose are rejected with 409
`ROBOT_MAP_MISMATCH` when live telemetry `mode.activeMap`/`activeMapSha256` differs from the House
Active Map, and 409 `ACTIVE_MAP_NOT_SET` without an Active Map. A Mission whose workflow `map_id`
is not the Active Map is rejected before dispatch with 409 `WORKFLOW_MAP_NOT_ACTIVE`. Direct Goal /
Initial Pose `mapId` must be the Active Map (`MAP_MISMATCH`).

## 4. Robot / MQTT changes

- `APPLY_MAP.params` = `{"name": "<stem>", "imageSha256": "<64 hex>"}`. The Gateway and the Mode
  Manager refuse a catalog map whose PGM SHA-256 differs (`MAP_HASH_MISMATCH`).
- Telemetry `mode` gains `activeMapSha256` (64 hex or null), the registry `image_sha256`.
- Mode Manager: a mode switch/apply that would exceed the systemd start limit (StartLimitBurst 5 /
  600 s) is refused before stopping anything (`MODE_SWITCH_RATE_LIMITED`); a failed relaunch after
  APPLY_MAP restores the previous registry/START and relaunches (`MAP_APPLY_FAILED_ROLLED_BACK`),
  never reporting `MAP_APPLIED`.
- `scripts/robot-up --approve-live` / `full_session.py` accept the hash-verified registered Active
  Map instead of a fixed name. Readiness distinguishes `SUBSYSTEM_READY` (map_server, AMCL, TF up)
  from `MOTION_READY` (verified localization on the Active Map + existing motion gates).
- Saved maps: `free_thresh 0.196` (confirmed); UNKNOWN never becomes FREE on save → reload;
  planner `allow_unknown: false`; the official map is not modified.

## 5. Backend notes (2026-11-10, offline H2 + opt-in PostgreSQL)

JSON shapes (every response uses the usual `{"data": ...}` envelope):

```json
GET /api/houses/{h}/maps → [ { "mapId": 101, "houseId": 10, "mapName": "Tầng 1", "robotMapKey": "map_one",
  "frameId": "map", "status": "READY", "resolution": 0.05, "originX": -10.0, "originY": -10.0, "originYaw": 0,
  "width": 384, "height": 384, "imageUrl": "/api/maps/101/image", "imageSha256": "<64 hex>|null",
  "active": true, "previousActive": false, "zoneCount": 2, "endpointCount": 4, "groupCount": 1 } ]
GET /api/houses/{h}/maps/active → one object of the list above (404 ACTIVE_MAP_NOT_SET)
POST .../maps/{mapId}/activate, POST .../maps/rollback, GET .../maps/activation →
{ "activeMapId": 101, "previousActiveMapId": null,
  "pending": { "mapId": 102, "requestId": "<uuid>", "status": "PENDING|CONFIRMED|FAILED|EXPIRED",
               "code": "MAP_APPLY_REQUESTED|MAP_APPLIED|<failure code>|null", "sentAt": "2026-11-10T12:00:00Z" } | null,
  "robotActiveMap": "map_one|null", "robotActiveMapSha256": "<64 hex>|null", "consistent": true }
```

`MapView` (`GET /api/houses/{h}/map`, `GET /api/maps/{id}`, import, register) gains `imageSha256`;
`WorkflowView` gains `mapId`; `WorkflowRequest`/`WorkflowCompositeRequest` accept optional `mapId`;
`MapDependencies` gains `workflowCount`; `MappingHouseMapRef` gains `imageSha256`; `RobotMode` gains
`activeMapSha256`. `RobotView.currentMapId` is kept and now holds the House Active Map id.

- **Activate/rollback** return the activation view: **202** when `APPLY_MAP` was sent, **200** when the House has
  no Robot at all (the Map becomes active immediately, nothing is sent; minimal rule so a House without a Robot
  stays usable). The OPERATION goes to the MQTT-configured Robot, which must belong to the House (else 503
  `ROBOT_OPERATION_UNAVAILABLE`); `ROBOT_BUSY` checks every Robot of the House. Other codes: 404 `MAP_NOT_FOUND`
  (Map not in the House), 409 `NO_PREVIOUS_MAP` (rollback without `previousActiveMapId`), 403 `HOUSE_OWNER_REQUIRED`.
- **Confirmation**: a telemetry `mode` with the request's `lastRequestId` and `lastResult == MAP_APPLIED`, `activeMap`
  and `activeMapSha256` equal to the Map → CONFIRMED (`previous_active_map_id` = old active). Same requestId with any
  other non-null `lastResult` → FAILED with that code; `MAP_APPLIED` with another name/hash → FAILED
  `ROBOT_MAP_MISMATCH`; a rejected OPERATION_ACK → FAILED with the ACK status. `lastResult: null` = still running.
  No confirmation within `app.mapping.activation-timeout-seconds` (180) → EXPIRED; a later confirmation is ignored.
  A Robot that does not send `activeMapSha256` can never confirm. Duplicate samples are idempotent. The pending
  request is in memory only: after a restart `pending` is null and the Active Map is unchanged; `consistent` shows a
  difference. `consistent` is false without live telemetry `mode` (e.g. a House without a Robot). No realtime event:
  the FE polls `GET .../maps/activation`.
- **GET `/api/houses/{h}/map`** (legacy): Active Map, else the only Map; 404 `MAP_NOT_FOUND` (no Map) or
  404 `ACTIVE_MAP_NOT_SET` (several Maps, none active). Import/register: 409 `MAP_KEY_EXISTS`; neither activates.
- **Delete**: 409 `MAP_ACTIVE` for the Active Map; deleting the rollback target clears `previous_active_map_id`.
  `MAP_IN_USE` now also counts workflows bound to the Map (any version, so an activated workflow keeps its Map
  forever, like history). `robotCount` = Robots of the House when the Map is active, else 0; `activeMissionCount` =
  executing Missions whose workflow uses the Map or whose Robot's House has it active.
- **Deactivate** (`PATCH /api/maps/{id}/status`) of the Active Map needs `detachInactiveRobots=true` (else 409
  `MAP_ROBOT_ASSIGNED`); the Active Map is not changed, so navigation fails closed with `ROBOT_MAP_UNAVAILABLE` until
  another Map is activated (an INACTIVE Map cannot be activated: `MAP_NOT_READY`).
- **Workflow binding**: `mapId` must be a Map of the House (404 `MAP_NOT_FOUND`); without it the current Map is
  kept, and a still unbound workflow with a NAVIGATE step is bound to the Active Map on composite create/update and
  on activation. Validation resolves keys on the workflow Map (else the Active Map). A new version copies the Map.
  The hidden `SYSTEM_DIRECT_GOAL` workflow stays unbound (each goal carries `mapId`); an unbound legacy workflow
  resolves on the Active Map.
- **Mission admission** (start and every WORKFLOW batch): only Missions with a NAVIGATE step or a bound workflow are
  checked, in order `ACTIVE_MAP_NOT_SET`/`ROBOT_MAP_UNAVAILABLE` → `WORKFLOW_MAP_NOT_ACTIVE` → `ROBOT_MAP_MISMATCH`;
  WAIT/sensor-only Missions of unbound workflows run as before. A queued Mission refused this way by the queue
  release is FAILED like any other start refusal (only `ROBOT_MODE_MAPPING` keeps the queue).
- **`ROBOT_MAP_MISMATCH`** (Mission start, Direct Goal, Initial Pose; not Confirm) uses live `mode` only: absent
  key, `mode: null` or stale telemetry → allowed as before; `activeMap` ≠ `robotMapKey` (including null) → refused;
  hashes compared only when both are known.
- **`image_sha256`**: computed from the stored PGM bytes on import/register; for legacy rows on first read through
  `MapView`/the list/activation when storage is readable (persisted by that read-write transaction); otherwise null
  and activation answers `MAP_HASH_UNKNOWN`.
- **T06 robot-scoped paths kept**: `.../robots/{r}/maps/apply {name}` activates the House Map whose `robotMapKey` is
  `name` (409 `MAP_NOT_FOUND` when the House has not registered it; no Robot catalog check) and `.../maps/rollback`
  activates the House rollback target with `APPLY_MAP` (never `ROLLBACK_MAP`); both still return 202
  `LocalizationRequestView`. `.../mapping/saved-maps/{name}/register` is new; `.../promote` is a deprecated alias with
  the same behaviour. Neither deletes a Map nor checks `ROBOT_BUSY` any more (nothing is replaced).
- `Robot.currentMap`/`currentZone` are no longer mapped; Configuration Sync uses the House Active Map. A legacy
  `robot.current_map_id` left by V63 (ambiguous case) still blocks deleting that Map through its foreign key
  (`MAP_IN_USE`), and a legacy `current_zone_id` blocks deleting that Zone (`RESOURCE_IN_USE`).
- V63 `backward_compatible: false` in `deploy/migration-policy.json`: an older app reads one Map per House and
  still uses `robot.current_map_id`. `GET /api/maps/{id}/dependencies` now runs in a read-write transaction (its
  House row lock failed on PostgreSQL in a read-only one).
