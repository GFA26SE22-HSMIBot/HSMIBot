# Robot Gateway Integration Contract — MQTT v2

Canonical machine schema: [mqtt-v2.schema.json](mqtt-v2.schema.json), byte-identical to Backend
`docs/mqtt-v2.schema.json` (`snapshot.sha256`). v2 replaces v1 entirely: the Backend Mission-only runtime
no longer has WorkflowRun/StepRun, so v1 messages are invalid on both sides. Scope: one robot, one
canonical Backend database, Missions with exactly one enabled step: CONDITION/WAIT (1 s) or
NAVIGATE/MOVE_TO_POINT.

## Connection and authority

MQTT **5**, TLS on port 8883, verified broker certificate/hostname, one username/password per principal.
QoS 1, retain false, UTF-8 JSON ≤4096 bytes for COMMAND, COMMAND_ACK, STEP_RESULT, RESULT_ACK and CANCEL;
TELEMETRY is QoS 0. No retained Last Will. Broker sessions are transport state, never execution authority.
The broker uses the authenticated username as client ID, so each principal holds one connection.

All topics live under `hsmibot/v2/robots/hsmibot/`:

| Suffix | Direction | Type | QoS | MQTT 5 expiry |
| --- | --- | --- | --- | --- |
| `commands` | Backend → Robot | COMMAND | 1 | WAIT: remaining command time; navigation: 1 s on every 50 ms renewal |
| `command-acks` | Robot → Backend | COMMAND_ACK | 1 | — |
| `step-results` | Robot → Backend | STEP_RESULT | 1 | — |
| `result-acks` | Backend → Robot | RESULT_ACK | 1 | 86400 s |
| `cancels` | Backend → Robot | CANCEL | 1 | 10 s |
| `telemetry` | Robot telemetry → Backend | TELEMETRY | 0 | 5 s |

Exact ACL (Robot `ops/mqtt/broker/acl`, Backend `deploy/mqtt/acl.example`); all other grants absent:

| Principal | Write | Read |
| --- | --- | --- |
| `hsmibot-backend-active` | commands, result-acks, cancels | command-acks, step-results, telemetry |
| `hsmibot-robot` | command-acks, step-results | commands, result-acks, cancels |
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
| COMMAND (WAIT) | `stepType:"CONDITION"`, `action:"WAIT"`, `input:{"duration_seconds":1}`, `expiresAt` RFC3339 UTC |
| COMMAND (navigation) | `stepType:"NAVIGATE"`, `action:"MOVE_TO_POINT"`, `input:{x,y,yaw,timeout_seconds,frame_id:"map",max_speed}`, `expiresAt` |
| COMMAND_ACK | `status:"RECEIVED"` |
| STEP_RESULT success | `status:"SUCCEEDED"`, `output` (WAIT `{"duration_seconds":1}`; navigation per schema), `error:null` |
| STEP_RESULT failure | `status:"FAILED"`, `output:null`, `error` nonblank ≤256 code points |
| RESULT_ACK | `status:"ACCEPTED"` |
| CANCEL | common fields only |
| TELEMETRY | `bootId`, `sequence`, `sentAt`, `pose`, `batteryMillivolts`, `navigation` (no mission identity) |

TELEMETRY `pose` is the TF transform `map → base_footprint` (AMCL republishes `map → odom` on every scan, so a
stationary robot still reports it), falling back to `/amcl_pose`; it is `null` when the newest observation is older than 5 s.

Navigation input: `timeout_seconds` 1..120, `max_speed` ≤0.2 m/s (Backend default 0.1), absolute pose
resolved by Backend from the House's READY map endpoint.

## Robot behavior (unchanged from v1 apart from identity)

- Durable journal record keyed by `(broker/topic namespace, robotId, commandId)` with the exact
  mission/step/input/expiry fingerprint is committed before COMMAND_ACK; conflicting reuse is rejected.
- Results are immutable, stored before publication and retried until a matching RESULT_ACK.
- The journal metadata version is `2` and its namespace includes the topic prefix: a v1 journal is
  refused (`JOURNAL_NAMESPACE_MISMATCH`). Use a new state directory; never erase v1 evidence.
- WAIT profile (C8 Gateway) accepts only WAIT commands and does not subscribe to `cancels`.
- FULL navigation profile: execution stops 2 s after the last renewal. CANCEL is validated strictly,
  tombstoned durably before PUBACK, zeroes the motor lease, cancels Nav2 and yields
  `FAILED / CANCELED_BY_BACKEND`. CANCEL before COMMAND makes that later COMMAND fail without dispatch.

## Backend behavior

- `POST /api/missions/{id}/start` dispatches the single step; navigation needs
  `MQTT_NAVIGATION_ENABLED=true` plus `MQTT_NAVIGATION_AUTHORITY_UNTIL` ≤24 h ahead.
- `POST /api/missions/{id}/cancel` on dispatched navigation stops the lease, commits CANCEL_REQUESTED,
  then publishes CANCEL every 500 ms for at most 10 s. `FAILED / CANCELED_BY_BACKEND` while
  CANCEL_REQUESTED becomes CANCELLED; any other failure stays FAILED; SUCCEEDED can win the race.
- TELEMETRY is accepted only for `MQTT_ROBOT_DATABASE_ID`, monotonic `sequence` within one `bootId`;
  `GET /api/robots/{id}/status` and `GET /api/houses/{houseId}/robots/status` expose it, display-only.
