# Robot Gateway Integration Contract — MQTT v2

Canonical machine schema: [mqtt-v2.schema.json](mqtt-v2.schema.json), byte-identical to Backend
`docs/mqtt-v2.schema.json` (`snapshot.sha256`). v2 replaces v1 entirely: the Backend Mission-only runtime
no longer has WorkflowRun/StepRun, so v1 messages are invalid on both sides. Scope: one robot, one
canonical Backend database, sequential multi-step Missions using CONDITION/WAIT (1..3600 s),
NAVIGATE/MOVE_TO_POINT, NAVIGATE/PATROL_ZONE, READ_ENVIRONMENT, ANALYZE_VISION, PLAY_AUDIO and CAPTURE_MEDIA.

## Connection and authority

MQTT **5**, TLS on port 8883, verified broker certificate/hostname, one username/password per principal.
QoS 1, retain false, UTF-8 JSON ≤4096 bytes for COMMAND, COMMAND_ACK, STEP_RESULT, RESULT_ACK and CANCEL;
TELEMETRY is QoS 0. No retained Last Will. Broker sessions are transport state, never execution authority.
The broker uses the authenticated username as client ID, so each principal holds one connection.

All topics live under `hsmibot/v2/robots/hsmibot/`:

| Suffix | Direction | Type | QoS | MQTT 5 expiry |
| --- | --- | --- | --- | --- |
| `commands` | Backend → Robot | WORKFLOW (a Mission's COMMANDs) | 1 | 1 s; resent only until COMMAND_ACK |
| `command-acks` | Robot → Backend | COMMAND_ACK | 1 | — |
| `step-results` | Robot → Backend | STEP_RESULT | 1 | — |
| `result-acks` | Backend → Robot | RESULT_ACK | 1 | 86400 s |
| `cancels` | Backend → Robot | CANCEL | 1 | 10 s |
| `telemetry` | Robot telemetry → Backend | TELEMETRY | 0 | 5 s |
| `operations` | Backend → Robot | OPERATION | 1 | 10 s |
| `operation-acks` | Robot → Backend | OPERATION_ACK | 1 | — |

Exact ACL (Robot `ops/mqtt/broker/acl`, Backend `deploy/mqtt/acl.example`); all other grants absent:

| Principal | Write | Read |
| --- | --- | --- |
| `hsmibot-backend-active` | commands, result-acks, cancels, teleop, config-sync/requests, operations | command-acks, step-results, telemetry, teleop-acks, operation-acks |
| `hsmibot-robot` | command-acks, step-results, teleop-acks, operation-acks | commands, result-acks, cancels, teleop, config-sync/requests, operations |
| `hsmibot-robot-telemetry` | telemetry | — |

The broker entrypoint/preflight require exactly these three password records. Backend
`MQTT_TOPIC_PREFIX=hsmibot/v2/robots/hsmibot` and Gateway `topic_prefix: "hsmibot/v2"` (the Gateway
appends `/robots/hsmibot`) yield the same topics; any change must be made on both sides and in the ACL.

## Common fields

| Field | Meaning |
| --- | --- |
| `schemaVersion` | JSON integer `2` |
| `type` | Exactly the message type of the topic |
| `robotId` | String `hsmibot`, not the numeric Robot primary key |
| `commandId` | Positive JSON integer ≤9223372036854775807; Backend GatewayCommand identity |
| `missionId` | Positive JSON integer ≤9223372036854775807; Mission owning the command |
| `missionStepId` | Positive JSON integer ≤9223372036854775807; MissionStep owning the command |

IDs are lossless 64-bit integers, never strings or floats. Unknown fields, duplicate keys, trailing JSON,
wrong version/robot/type/topic are invalid. JSON null and a missing field are different.

| Type | Additional required fields |
| --- | --- |
| COMMAND (WAIT) | `stepType:"CONDITION"`, `action:"WAIT"`, `input:{"duration_seconds":1..3600}`, `expiresAt` RFC3339 UTC (the C8 WAIT-only profile still accepts only `1`) |
| COMMAND (navigation) | `stepType:"NAVIGATE"`, `action:"MOVE_TO_POINT"`, `input:{x,y,yaw,timeout_seconds,frame_id:"map",max_speed,speed_zones?}`, `expiresAt` |
| COMMAND (PATROL_ZONE) | `stepType:"NAVIGATE"`, `input:{waypoints[1..16 of {x,y,yaw,media_id}], leg_timeout_seconds 1..120, max_speed ≤0.25, max_angular? ≤0.5, frame_id:"map", sensors[1..4], person:{timeout_seconds 1..30, min_confidence 0..1, max_age_seconds 1..10, capture_seconds 1..10}, return_to_start?, speed_zones?}`; media IDs distinct, reserved by the Backend, one per waypoint |
| COMMAND (READ_ENVIRONMENT) | `stepType:"SENSE_AND_DETECT"`, `input:{sensors[1..4 unique of SMOKE,TEMPERATURE,HUMIDITY,AIR_QUALITY], duration_seconds?1..60, sample_interval_ms 100..10000}` |
| COMMAND (ANALYZE_VISION) | `stepType:"SENSE_AND_DETECT"`, `input:{mode PERSON_DETECTION\|FACE_DETECTION\|FACE_RECOGNITION\|MOTION, timeout_seconds 1..30, min_confidence? (detection modes), max_age_seconds? 1..10}` |
| COMMAND (PLAY_AUDIO) | `stepType:"EXECUTE_ACTION"`, `input:{mode:"TTS", content 1..200}` (no verified SIREN sound) |
| COMMAND (CAPTURE_MEDIA) | `stepType:"EXECUTE_ACTION"`, `input:{mode:"SNAPSHOT",media_id}` or `{mode:"VIDEO",media_id,duration_seconds:1..15}`; Backend reserves the numeric media ID |
| COMMAND_ACK | `status:"RECEIVED"` |
| STEP_RESULT success | `status:"SUCCEEDED"`, `output` exactly one of the shapes below, `error:null` |
| STEP_RESULT failure | `status:"FAILED"`, `output:null`, `error` nonblank ≤256 code points |
| RESULT_ACK | `status:"ACCEPTED"` |
| CANCEL | common fields only |
| TELEMETRY | `bootId`, `sequence`, `sentAt`, `pose`, `batteryMillivolts`, `navigation`, optional `plan`, `environment`, `localization`, `mode`, `teleop` (no mission identity) |
| OPERATION / OPERATION_ACK | no command identity: `requestId` UUID instead; see Robot behavior below |

TELEMETRY `pose` is the TF transform `map → base_footprint` (AMCL republishes `map → odom` on every scan, so a
stationary robot still reports it), falling back to `/amcl_pose`; it is `null` when the newest observation is older than 5 s.
`plan` is the latest Nav2 global plan (`/plan`, frame `map`) reduced to 2..32 points at cm precision
(`{"frameId":"map","ageMs":…,"points":[[x,y],…]}`); it is display-only and **omitted** (not `null`) when no
plan arrived in the last 3 s, so a Backend must accept TELEMETRY with and without it.

TELEMETRY `host` (optional, display only) is `{ageMs, hostname, model, serial, cpuCount, cpuPercent, cpuTempC,
memoryPercent, uptimeSeconds}` read from the Pi (`/proc`, thermal zone, hostname). A field the process cannot
read is `null`, never guessed. The key is omitted only by an older Robot. It never grants execution authority.

TELEMETRY `teleop` (optional, display only) is `{maxLinearSpeed, maxAngularSpeed}`: the velocity ceilings this
Gateway will actually admit, so a Web App can bound its sliders instead of hard-coding a limit. The linear value
comes from `full_protocol.max_linear_speed()`, the same rule `FullRos.teleop` enforces, so the reported ceiling and
the enforced one cannot drift; `HSMIBOT_MAX_LINEAR_SPEED` must therefore reach the telemetry unit as well as the
Gateway (`ops/bringup/hsmibot-containers.sh` passes it to both). `maxLinearSpeed` is `0.0` when the configured value
is missing or outside `[0.05, 0.5]`, which means this robot refuses Teleop; `maxAngularSpeed` is fixed at `0.5` and
does not depend on the linear profile. The key being absent is an older Gateway, not a ceiling of zero. It never
grants execution authority: a sample above the ceiling is rejected with `TELEOP_NOT_READY`, never clamped.

TELEMETRY `localization` (optional, display only; [navigation operations v1](../navigation-ops-v1.md) section 3) is
`{status READY|UNVERIFIED, startPose CONFIGURED|UNCONFIGURED|INVALID, amcl ACTIVE|INACTIVE, ageMs, covariance}`
from the Gateway's `/full/localization_status`, with `covariance` `{x,y,yaw}` standard deviations (m, m, rad) of the
latest `/amcl_pose` or `null`. The key is absent when the telemetry config disables the source
(`localization_topic: null`) and `null` when the status is older than 3 s. It never grants execution authority.

TELEMETRY `mode` (optional; [Mapping Studio v1](../mapping-studio-v1.md) section 3) is
`{mode NAVIGATION|MAPPING, state ACTIVE|SWITCHING|FAILED, activeMap, activeMapSha256, previousMap, maps[≤32],
lastRequestId, lastResult, ageMs 0..60000}` read from the host Mode Manager's `status.json` (`ageMs` from its
`updatedAt`). `activeMapSha256` ([Multi-Map v1](../multi-map-v1.md) section 4) is the registry `image_sha256` of the
hash-verified active map or `null`; it is optional in the schema so older Robots stay valid, and this Robot always
sends it. The key is absent when the telemetry config disables it (`mode_status_path: null`) or no `status.json`
exists (no Mode Manager: NAVIGATION), and `null` when the file is unreadable/invalid or older than 60 s.

Navigation input: `timeout_seconds` 1..600 (default 600), the Nav2 execution deadline of one goal measured from
goal acceptance (never including the COMMAND_ACK wait); `max_speed` ≤0.25 m/s (default 0.20), optional
`max_angular` ≤0.5 rad/s (default 0.50), absolute pose resolved by Backend from the House's READY map endpoint.
PATROL_ZONE keeps `leg_timeout_seconds` 1..120.

`speed_zones` (optional, MOVE_TO_POINT and PATROL_ZONE): 1..8 `{max_speed (0,0.25], max_angular (0,0.8],
polygon [3..8 of [x,y]] in map}` SPEED zones the Backend resolved for this Mission; the Robot never receives
the Zone itself. Every lease tick the Gateway compares the localized `map → base_footprint` pose with each
polygon inflated by 0.30 m (footprint radius 0.20 + localization tolerance 0.10, 0.10 m exit hysteresis) and
publishes `min(max_speed, applicable zone limits)` on `/full/speed_limit` (absolute `nav2_msgs/SpeedLimit`); with no
fresh pose every zone applies. The same pose rule lowers rotation through DWB `FollowPath.max_vel_theta` and
behavior_server `max_rotational_vel`. A limit that cannot be published stops the step (`SPEED_LIMIT_NOT_APPLIED`
for PATROL_ZONE). Teleop keeps its own 0.20 m/s default.

`return_to_start` (optional boolean, PATROL_ZONE, default `false`): `false` ends the patrol at the last waypoint so
consecutive patrols form one route (A1..A4 → B1..B3) without revisiting the first waypoint.

Success outputs (fixed keys, `null` when not measured):

| Action | `output` |
| --- | --- |
| WAIT | `{"duration_seconds":N}`, N equal to the command's `duration_seconds` |
| MOVE_TO_POINT | `{"action":"MOVE_TO_POINT"}` |
| PATROL_ZONE | `{action, person_detected, stops}`; `stops` has one `{smoke, temperature, humidity, air_quality_raw, person_count, media_id}` per waypoint in order (`null` where that read failed); `media_id` only where `person_count > 0`, and `person_detected` is true exactly when some stop has a person |
| READ_ENVIRONMENT | `{action, sensors, sample_count, smoke, temperature, humidity, air_quality_raw}`: raw MQ2/MQ135 ADC and DHT22 maxima, not calibrated units |
| ANALYZE_VISION | `{action, mode, detected, count, max_confidence, recognition_status, person_id, unknown_person}`; FACE_RECOGNITION is experimental, never liveness-verified |
| PLAY_AUDIO | `{action, mode:"TTS", backend: WONDERECHO_PRESET\|ESPEAK_NG_ALSA}` |
| CAPTURE_MEDIA | `{action, mode, media_id, mime_type, size_bytes, duration_seconds, upload_status:"AVAILABLE"}`; JPEG snapshot has null duration, VIDEO is MP4/H.264 or WebM/VP8 |

## Robot behavior (unchanged from v1 apart from identity)

- Durable journal record keyed by `(broker/topic namespace, robotId, commandId)` with the exact
  mission/step/input/expiry fingerprint is committed before COMMAND_ACK; conflicting reuse is rejected.
- Results are immutable, stored before publication and retried until a matching RESULT_ACK.
- The journal metadata version is `2` and its namespace includes the topic prefix: a v1 journal is
  refused (`JOURNAL_NAMESPACE_MISMATCH`). Use a new state directory; never erase v1 evidence.
- WAIT profile (C8 Gateway) accepts only WAIT commands and does not subscribe to `cancels`.
- FULL profile (the single robot principal): one execution at a time of WAIT, MOVE_TO_POINT or an effect.
  The Backend sends a Mission's Robot steps together as `{schemaVersion:2,type:"WORKFLOW",robotId,missionId,
  commands:[COMMAND...]}` (≤32 commands, ≤32768 bytes; each COMMAND unchanged and ≤4096 bytes). The Gateway
  validates every COMMAND before queuing any, ACKs each, runs them strictly in order and reports one STEP_RESULT
  per step; after a failed step the rest of that Mission fails with `PREVIOUS_STEP_FAILED` without running.
  Another Mission is rejected while one is queued or running. MOVE_TO_POINT needs no Backend renewal: it ends at
  its own `timeout_seconds` (`NAVIGATION_EXECUTION_TIMEOUT`) while the Gateway renews the local motor lease, and
  its goal only has to be a FREE cell of the official map (Sync Now not required). PATROL_ZONE is one step: the
  Gateway drives to every waypoint in order and then back to the first unless `return_to_start` is false (one waypoint is visited once), each leg a
  Nav2 goal with `leg_timeout_seconds` admitted again before it starts (`PATROL_NAVIGATION_NOT_READY`). At every
  waypoint the motor lease is zeroed and two effects run in turn: one READ_ENVIRONMENT sample (5 s) and a
  PERSON_DETECTION watch that captures one BEST_SHOT JPEG to that waypoint's `media_id` (timeout + 2 + capture + 40 s).
  A failed or late read only nulls that reading; a failed leg fails the step (`NAV2_EXECUTION_FAILED`, latches like
  MOVE_TO_POINT). The step bound is legs × `leg_timeout_seconds` + waypoints × both effect bounds
  (`NAVIGATION_EXECUTION_TIMEOUT`); nothing else runs and Sync Now cannot apply meanwhile. WAIT runs in the Gateway; READ_ENVIRONMENT, ANALYZE_VISION
  PLAY_AUDIO and CAPTURE_MEDIA run in `robot_agent_effects` over `/full/effect_request` → `/full/effect_result`, admitted only
  when that node is the sole reader/writer and publishes nothing else. Effects need no renewal, fail with
  `EXECUTION_TIMEOUT` after their bound (READ_ENVIRONMENT duration + 5 s, ANALYZE_VISION timeout + 2 s,
  PLAY_AUDIO 20 s, CAPTURE_MEDIA snapshot 45 s or video duration + 75 s) and never latch the navigation fault. The Gateway compacts the Agent's detailed output
  into the fixed shape above before the 4096-byte envelope. CANCEL is validated strictly, tombstoned
  durably before PUBACK, zeroes the motor lease, cancels Nav2 (an effect cannot be interrupted; its late
  result is ignored) and yields `FAILED / CANCELED_BY_BACKEND`; the Mission's still-queued steps fail with the same
  error without running, even before their own CANCEL arrives. CANCEL before COMMAND makes that later
  COMMAND fail without dispatch.
- Operations channel (FULL profile; [navigation operations v1](../navigation-ops-v1.md) section 2). An OPERATION
  `{schemaVersion:2,type:"OPERATION",robotId,requestId (lower-case UUID),operation,sentAt,expiresAt,params}` with
  `0 < expiresAt - sentAt ≤ 10 s` is answered by exactly one OPERATION_ACK
  `{schemaVersion:2,type:"OPERATION_ACK",robotId,requestId,operation,accepted,status,observedAt}` whenever its
  `requestId` and `operation` are well formed; a redelivered `requestId` (last 128) re-sends the original ACK and
  never executes again. Operations never move the robot: `SET_INITIAL_POSE` (`params:{map:{name,resolution,originX,
  originY,width,height},x,y,yaw,saveAsStart}`) publishes one `/initialpose` on the active official map and leaves
  localization UNVERIFIED; `CONFIRM_LOCALIZATION` (`params:{}`) is the MQTT form of `/full/verify_localization`
  with AMCL σxy ≤ 0.30 m and σyaw ≤ 0.35 rad. Both are refused with `ROBOT_BUSY` while any journal step, Nav2 goal,
  effect or Teleop session is active and `GOAL_UNRESOLVED` while a navigation fault is latched; other codes:
  `INVALID_OPERATION`, `REQUEST_EXPIRED`, `MAP_MISMATCH`, `POSE_NOT_FREE`, `START_POSE_SAVE_UNAVAILABLE`,
  `LOCALIZATION_EVIDENCE_MISSING`, `LOCALIZATION_UNCERTAIN`, `NOT_READY`. `saveAsStart` writes START only when
  `HSMIBOT_START_POSE` names a writable file outside the read-only navigation config/map binds (atomic, previous file
  kept as `*.previous`); otherwise, when the Mode Manager is available, it enqueues a host `SAVE_START` and ACKs
  `INITIAL_POSE_PUBLISHED_START_SAVE_REQUESTED`; else `START_POSE_SAVE_UNAVAILABLE`. "Official map" above means the
  hash-pinned registered map (`active-map.json`, default `map_apartment_20261104`).
- Mapping Studio operations ([Mapping Studio v1](../mapping-studio-v1.md) section 2), same envelope and ACK rules:
  `START_MAPPING`, `STOP_MAPPING`, `ROLLBACK_MAP` (`params:{}`), `SAVE_MAP` (`params:{name}`,
  `^[a-z][a-z0-9_]{2,47}$`) and `APPLY_MAP` (`params:{name,imageSha256}`, [Multi-Map v1](../multi-map-v1.md):
  `name` a catalog stem `^[A-Za-z][A-Za-z0-9_-]{0,63}$`, `imageSha256` 64 lower-case hex; a bad name is
  `MAP_NAME_INVALID`, a missing/bad hash `INVALID_OPERATION`). The Gateway checks idle (`ROBOT_BUSY`,
  `GOAL_UNRESOLVED`), a fresh (≤ 10 s) Mode Manager status and a writable request spool
  (`MODE_MANAGER_UNAVAILABLE`), `MODE_SWITCH_IN_PROGRESS`, `MODE_MISMATCH`, `MAP_EXISTS`, `MAP_NOT_FOUND`,
  `MAP_NOT_READY`, `NO_PREVIOUS_MAP` and, for APPLY_MAP, that the SHA-256 of the catalog PGM named by
  `slam/maps/<name>.yaml` equals `imageSha256` (`MAP_HASH_MISMATCH`), then writes one host request and ACKs
  `MODE_CHANGE_REQUESTED`, `MAP_SAVE_REQUESTED`, `MAP_APPLY_REQUESTED` or `MAP_ROLLBACK_REQUESTED`; the outcome
  arrives in TELEMETRY `mode` (`MAP_APPLIED`, or e.g. `MAP_HASH_MISMATCH`, `MODE_SWITCH_RATE_LIMITED`,
  `MAP_APPLY_FAILED_ROLLED_BACK`, `SWITCH_FAILED`). An APPLY_MAP never starts a Mission or Nav2 goal.
  In MAPPING (or while switching) navigation dispatch, `SET_INITIAL_POSE` and `CONFIRM_LOCALIZATION` are refused
  (`MODE_MISMATCH`), and Teleop is admitted only on the mapping graph (slam_toolbox + the FULL motor chain).
- Start the effects node beside the FULL Gateway: `ros2 run robot_agent robot_agent_effects` (needs the
  Arduino serial device, Vision Worker topics, WonderEcho I2C bus or eSpeak, and the existing RGB topic
  `/aurora/rgb/image_raw` for capture). See [capture setup](../../../ops/mqtt/CAPTURE-MEDIA.md).

## Backend behavior

- `POST /api/missions/{id}/start` runs the enabled steps in order; every Robot step up to the next CHECK_IF goes
  out in one WORKFLOW message; navigation needs `MQTT_NAVIGATION_ENABLED=true` plus
  `MQTT_NAVIGATION_AUTHORITY_UNTIL` ≤24 h ahead, checked once at start.
- `POST /api/missions/{id}/cancel` commits CANCEL_REQUESTED, then publishes CANCEL for every sent, unfinished
  command of the Mission every 500 ms for at most 10 s. `FAILED / CANCELED_BY_BACKEND` while
  CANCEL_REQUESTED becomes CANCELLED; any other failure stays FAILED; SUCCEEDED can win the race.
- TELEMETRY is accepted only for `MQTT_ROBOT_DATABASE_ID`, monotonic `sequence` within one `bootId`;
  `GET /api/robots/{id}/status` and `GET /api/houses/{houseId}/robots/status` expose it, display-only.
