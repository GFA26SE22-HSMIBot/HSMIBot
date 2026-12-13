# Navigation operations v1 — Direct Goal, Initial Pose, localization status

Status: source contract for T03/T05 (2026-11-10). Offline-verified only; no broker, Pi,
ROS runtime or motor acceptance is implied. Mission/Workflow MQTT v2 contracts are unchanged.

## 1. Direct Goal (T03) — REST only, reuses Mission MOVE_TO_POINT

The FE never talks to the Robot. A Direct Goal is an internal one-step Mission
(`NAVIGATE/MOVE_TO_POINT`) created and started by the Backend, so the existing Mission
exclusivity (`ROBOT_BUSY`), WORKFLOW dispatch, COMMAND_ACK 60 s window, Nav2 execution
deadline (`timeout_seconds` 1..600, default 600, measured by the Robot from goal acceptance),
CANCEL, STEP_RESULT and UNKNOWN-goal fencing all apply unchanged. The MQTT payload is the
existing MOVE_TO_POINT input `{x, y, yaw, timeout_seconds, frame_id:"map", max_speed}`.
No MQTT or Robot change is needed for Direct Goal.

The Backend keeps one hidden system Workflow per House (`workflow_type = SYSTEM_DIRECT_GOAL`)
only to satisfy the Mission source invariant. It is never listed, editable, schedulable or
usable through `POST /api/houses/{houseId}/missions`.

| Method | Path | Notes |
| --- | --- | --- |
| POST | `/api/houses/{houseId}/robots/{robotId}/navigation/goals` | ACTIVE member; body below; 201 `DirectGoalView` |
| GET | `/api/houses/{houseId}/robots/{robotId}/navigation/goals/current` | latest Direct Goal of this Robot; 404 `DIRECT_GOAL_NOT_FOUND` |
| GET | `/api/houses/{houseId}/robots/{robotId}/navigation/goals/{missionId}` | one Direct Goal |
| POST | `/api/houses/{houseId}/robots/{robotId}/navigation/goals/{missionId}/cancel` | same rules as Mission cancel |

Request `DirectGoalRequest`:

```json
{ "mapId": 101, "x": 1.25, "y": -0.50, "yaw": 1.5708, "timeoutSeconds": 600, "maxSpeed": 0.1 }
```

- `mapId` required, must be the House's READY Map (else 409 `MAP_MISMATCH` / `ROBOT_MAP_UNAVAILABLE`).
- `x`,`y` metres in frame `map`; must lie inside the Map raster
  `originX <= x < originX + width*resolution` (same for y). Maps with `originYaw != 0` are rejected
  (409 `MAP_ROTATION_UNSUPPORTED`) because FE/BE do not rotate rasters.
- Not inside an ACTIVE `KEEP_OUT` Zone polygon (409 `GOAL_IN_KEEP_OUT_ZONE`).
- `yaw` radians, finite, normalized to [-π, π].
- `timeoutSeconds` optional 1..600, default 600. `maxSpeed` optional (0, 0.20], default 0.10.
- Rejected with 409 `ROBOT_BUSY` while any Mission of the Robot is QUEUED or executing, and
  409 `TELEOP_ACTIVE` while a Teleop control window is live. 503 `ROBOT_EXECUTION_UNAVAILABLE`
  when MQTT is not configured for the Robot.
- The Robot still checks the goal against FREE space of its own official map at admission.

`DirectGoalView`:

```json
{ "missionId": 900, "houseId": 10, "robotId": 3, "mapId": 101, "x": 1.25, "y": -0.5, "yaw": 1.5708,
  "missionStatus": "RUNNING", "goalStatus": "RUNNING", "errorCode": null, "errorMessage": null,
  "createdAt": "...", "startedAt": "...", "completedAt": null }
```

`goalStatus` mapping from Mission status: QUEUED → PENDING, RUNNING → RUNNING,
CANCEL_REQUESTED → CANCELING, RECONCILING → RECONCILING, COMPLETED → SUCCEEDED,
FAILED → FAILED, CANCELLED → CANCELED. `errorCode` is the Robot step error when it is an
upper-case code (e.g. `NAVIGATION_EXECUTION_TIMEOUT`, `NAV2_EXECUTION_FAILED`, `CANCELED_BY_BACKEND`).
A cancel is never reported as SUCCEEDED; RECONCILING means the physical outcome is unknown.
Realtime: the usual `mission.status.changed` / `mission.step.*` events on `/topic/houses/{id}/missions`.

## 2. Robot operations channel (T05)

New topics under the existing prefix `hsmibot/v2/robots/hsmibot`:

| Topic | Direction | QoS | Notes |
| --- | --- | --- | --- |
| `{prefix}/operations` | Backend → Robot | 1, not retained, message expiry 10 s | `OPERATION` |
| `{prefix}/operation-acks` | Robot → Backend | 1, not retained | `OPERATION_ACK` |

`OPERATION`:

```json
{ "schemaVersion": 2, "type": "OPERATION", "robotId": "hsmibot",
  "requestId": "3f0c2a8e-6b1d-4c1e-9a55-0d7f1d7f6a01",
  "operation": "SET_INITIAL_POSE",
  "sentAt": "2026-11-10T12:00:00Z", "expiresAt": "2026-11-10T12:00:10Z",
  "params": { "map": { "name": "map_apartment_20261104", "resolution": 0.05,
                        "originX": -0.634, "originY": -3.88, "width": 120, "height": 160 },
              "x": 1.2, "y": -0.4, "yaw": 0.0, "saveAsStart": false } }
```

- `requestId`: lower-case UUID (36 chars). `expiresAt - sentAt` in (0, 10] s; the Robot rejects
  an expired request and never executes it late.
- `operation` ∈ `SET_INITIAL_POSE`, `CONFIRM_LOCALIZATION`, `AUTO_LOCALIZE`. `CONFIRM_LOCALIZATION` and
  `AUTO_LOCALIZE` have `params: {}`.
- `SET_INITIAL_POSE.params.map` identifies the map version: `name` is the Backend `robotMapKey`
  (YAML stem on the Robot); resolution/origin/width/height must match the Robot's active
  map (tolerance 1e-6 m). `x`,`y` |≤ 1000|, `yaw` in [-π, π], `saveAsStart` boolean.

`OPERATION_ACK`:

```json
{ "schemaVersion": 2, "type": "OPERATION_ACK", "robotId": "hsmibot",
  "requestId": "3f0c2a8e-6b1d-4c1e-9a55-0d7f1d7f6a01", "operation": "SET_INITIAL_POSE",
  "accepted": true, "status": "INITIAL_POSE_PUBLISHED", "observedAt": "2026-11-10T12:00:00.300Z" }
```

`status` is an upper-case code `[A-Z0-9_]{1,80}`:

| Code | accepted | Meaning |
| --- | --- | --- |
| `INITIAL_POSE_PUBLISHED` | true | `/initialpose` published; localization is UNVERIFIED until confirmed |
| `INITIAL_POSE_PUBLISHED_START_SAVED` | true | as above and START written for the active map |
| `INITIAL_POSE_PUBLISHED_START_SAVE_FAILED` | true | pose published, START unchanged |
| `LOCALIZATION_CONFIRMED` | true | LocalizationGuard READY after live evidence + covariance checks |
| `AUTO_LOCALIZE_PUBLISHED` | true | the current scan fits one place of the active map; `/initialpose` published there (UNVERIFIED) |
| `REQUEST_EXPIRED` | false | received after `expiresAt` |
| `INVALID_OPERATION` | false | envelope/params invalid |
| `ROBOT_BUSY` | false | journal step, Nav2 goal, Teleop authority or effect active |
| `GOAL_UNRESOLVED` | false | a navigation fault/UNKNOWN goal is latched and not proven idle |
| `MAP_MISMATCH` | false | map name/version differs from the Robot's active map |
| `POSE_NOT_FREE` | false | pose outside the map or not a FREE cell |
| `START_POSE_SAVE_UNAVAILABLE` | false | saveAsStart requested but no writable START path configured |
| `LOCALIZATION_EVIDENCE_MISSING` | false | AMCL/scan/TF/START evidence not live |
| `LOCALIZATION_UNCERTAIN` | false | AMCL covariance above limits (σxy > 0.30 m or σyaw > 0.35 rad) |
| `NOT_READY` | false | Gateway localization guard unavailable |
| `SCAN_UNAVAILABLE` | false | AUTO_LOCALIZE: no fresh `/scan_raw` or no base<-laser TF |
| `AUTO_LOCALIZE_NO_MATCH` | false | the scan fits nowhere well enough (or only in a non-FREE cell) |
| `AUTO_LOCALIZE_AMBIGUOUS` | false | two distinct poses (> 0.5 m or > 30°) fit almost equally; nothing published |
| `AUTO_LOCALIZE_TIMEOUT` | false | the search exceeded its time budget; nothing published |

Duplicate `requestId` re-sends the original ACK and never re-executes.

Publishing `/initialpose` never makes localization READY: the existing LocalizationGuard resets
its confirmation on every `/initialpose`. AMCL may refine the estimate from LiDAR; a click far
from the true pose is not expected to converge. Confirmation requires live AMCL ACTIVE, single
`/amcl_pose` owner, fresh scan and TF, a configured START for the active map and the covariance
limits above; it is revoked automatically on evidence loss as before.

`AUTO_LOCALIZE` searches every FREE cell and heading of the active map for where the current scan fits
(`robot_mqtt_gateway/scan_match.py`), then publishes `/initialpose` exactly like `SET_INITIAL_POSE`
without `saveAsStart`. Every `/initialpose` and every `LOCALIZATION_UNCERTAIN` is followed by up to ten
AMCL no-motion updates (0.3 s apart) so a stationary robot can converge. It never moves the robot, never
writes START and never confirms; the operator saves START with `SET_INITIAL_POSE` (`saveAsStart`).

Save as START is opt-in on the Robot: only when `HSMIBOT_START_POSE` points to a writable file
outside the read-only config bind. It is written only when the user selects it, validated with the
same START rules (official active map, FREE cell), atomically, keeping the previous file as
`*.previous` for rollback.

### Alert location on the operations channel

`AUTO_LOCALIZE` continues to accept empty parameters for existing Web clients. An explicit
`{"purpose":"MANUAL"}` has the same behavior. For an alert, Backend sends
`{"purpose":"ALERT","eventAt":"2026-12-12T10:25:31Z"}` with the usual request ID, timestamps
and expiry. The capture time may precede the request by up to six seconds.

An `ALERT` operation checks odometry from the earlier of the event and the scan or AMCL
sample through completion. The Robot first considers fresh AMCL with bounded covariance.
Otherwise it uses the same scan matcher as manual localization. An accepted ACK uses
`ALERT_LOCATION_RESOLVED` with a `result` containing `mapKey`, `mapSha256`, `x`, `y`,
`yaw`, `source` (`AMCL` or `SCAN_MATCHING`) and `localizedAt`. Coordinates use the map
frame, metres and radians. `localizedAt` is the end of the verified odometry interval. The result
leaves `/initialpose`, START and navigation readiness alone.

Backend delivers alerts and evidence independently, then matches each ACK to its request
ID and active map. One request can update several alerts from the verified interval.
Where no measured zone is available during a Mission, recent route or endpoint evidence
can supply an estimated zone. Backend publishes location changes through STOMP
`alert.updated` with reason `LOCATION`.

### Preparation before a Mission

For a Mission whose map can be verified, Backend adds
`"missionMap":{"key":"home","sha256":"<PGM SHA-256>"}` to the existing
`WORKFLOW` envelope. Both scheduled and manually started Missions use the same
path. Each valid step receives its usual `COMMAND_ACK` before any preparatory work.
Map-less non-navigation workflows and system workflows retain their existing admission.

Before dispatching any Robot step, the Gateway allows up to 30 seconds for preparation,
with at most one retry. It validates the registered map and configured START, uses a
fresh stationary LiDAR scan, rejects ambiguous matches, then publishes the matching
pose to `/initialpose`. It confirms only after two fresh, distinct AMCL samples agree
with the match and with one another. The covariance limits are 0.30 m per axis and
20 degrees in yaw. The Gateway checks AMCL, TF, odometry, the Nav2 server and its motor
graph before the first dispatch. START keeps its configured coordinates. The
preparation time is separate from the step execution timeout.

While preparing, telemetry carries `localization.missionId` with status
`UNVERIFIED`. Backend exposes `executionPhase=LOCALIZING` for that Mission.
A valid stop, cancel, fire event, map mismatch or failed preparation keeps the
Mission from starting. Any location request already in progress finishes on the same
scan worker before Mission matching starts. An alert received during Mission
preparation can use the confirmed pose when the odometry interval covers its event.
No new MQTT topic is needed.

## 3. Telemetry `localization` (optional key)

```json
"localization": { "status": "UNVERIFIED", "startPose": "CONFIGURED", "amcl": "ACTIVE",
                  "ageMs": 400, "covariance": { "x": 0.21, "y": 0.18, "yaw": 0.12 } }
```

- `status` ∈ READY, UNVERIFIED; `startPose` ∈ CONFIGURED, UNCONFIGURED, INVALID;
  `amcl` ∈ ACTIVE, INACTIVE; `ageMs` 0..60000; `covariance` standard deviations (m, m, rad)
  from the latest `/amcl_pose`, each 0..100, or null (the Robot reports null above 100 because the
  Backend rejects the whole TELEMETRY sample on an out-of-range value).
- Absent key: the Robot has no localization source (older Gateway). `null`: source configured
  but no fresh status. Display only; it never grants execution authority.

## 4. Backend REST for localization

| Method | Path | Notes |
| --- | --- | --- |
| POST | `/api/houses/{houseId}/robots/{robotId}/localization/initial-pose` | OWNER; 202 `LocalizationRequestView` |
| POST | `/api/houses/{houseId}/robots/{robotId}/localization/confirm` | OWNER; 202 |
| GET | `/api/houses/{houseId}/robots/{robotId}/localization/requests/{requestId}` | ACTIVE member |

Initial pose body: `{ "mapId": 101, "x": 1.2, "y": -0.4, "yaw": 0.0, "saveAsStart": false }`
with the same Map/bounds/KEEP_OUT checks as Direct Goal. Both POSTs are rejected with 409
`ROBOT_BUSY` while any Mission is executing and 409 `TELEOP_ACTIVE` during a Teleop window,
503 `ROBOT_OPERATION_UNAVAILABLE` when MQTT is not ready.

`LocalizationRequestView`: `{ requestId, operation, status: SENT|ACCEPTED|REJECTED|EXPIRED,
code, sentAt, observedAt }` (in-memory, bounded; EXPIRED when no ACK 15 s after send).
Realtime `robot.operation.ack` on `/topic/houses/{id}/robot`. `GET /api/robots/{id}/status`
gains `localization` (same fields as telemetry plus `live` freshness flag).

## 5. Backend implementation notes (2026-11-10, offline H2 tests only)

- Error codes not named above: out-of-raster `x`/`y` → 400 `COORDINATE_OUT_OF_BOUNDS`; non-READY or missing
  Map → 409 `ROBOT_MAP_UNAVAILABLE`; Robot not in House → 404 `ROBOT_NOT_FOUND`; localization POSTs by a
  MEMBER → 403 `HOUSE_OWNER_REQUIRED`; unknown request → 404 `LOCALIZATION_REQUEST_NOT_FOUND`;
  idempotency body mismatch → 409 `MISSION_REQUEST_KEY_CONFLICT`. A point on a KEEP_OUT boundary is inside.
- Direct Goal accepts the optional `Idempotency-Key` header (same rules as Mission creation) and an optional
  `reason` query parameter on cancel. Missions carry `triggerType = DIRECT_GOAL`; the step snapshot holds
  `staticConfig {schemaVersion:1, target:{mapId,x,y,yaw}, maxSpeed}`, re-validated against the READY Map
  when the command is built. `target` is refused for any Mission whose Workflow is not `SYSTEM_DIRECT_GOAL`.
- Direct Goal is refused while a Mission is QUEUED or executing; initial pose/confirm only while one is
  executing (RUNNING, PAUSED, CANCEL_REQUESTED, RECONCILING). `TELEOP_ACTIVE` means a non-stop Teleop
  command within its 350 ms control window.
- Status `localization`: `null` when the latest telemetry has no `localization` key; an object with null
  fields and `live = false` when the Robot sent `localization: null`. `live` = Backend hold time + `ageMs`
  ≤ `app.robot.mqtt.telemetry-online-seconds` (default 5 s).
- The first OPERATION_ACK of a request wins; a late ACK after the 15 s EXPIRED view is still recorded.
