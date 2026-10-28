# MQTT v1 extension — CANCEL and TELEMETRY

Additive to [the v1 contract](robot-gateway-mqtt-v1.md) and the FULL navigation profile
([FULL-01D](../../../ops/mqtt/FULL-01D-NAVIGATION.md), FULL-01E (Backend `docs/full01e-integration.md`)). The canonical WAIT schema,
the four existing topics, their payloads and the C8 WAIT profile are unchanged. The C8 WAIT Gateway
does not subscribe to `cancels`; only the FULL navigation Gateway does.

This document is the shared source for Backend and Robot; the Robot repository carries the same text
(links adjusted) at `docs/contracts/mqtt-v1/mqtt-v1-extensions.md`.

## Topics and broker ACL

All topics live under `hsmibot/v1/robots/hsmibot/`. Retain is always false.

| Suffix | Direction | Type | QoS | MQTT 5 expiry |
| --- | --- | --- | --- | --- |
| `commands` | Backend → Robot | COMMAND | 1 | WAIT: remaining command time; FULL: 1 s on every renewal |
| `command-acks` | Robot → Backend | COMMAND_ACK | 1 | — |
| `step-results` | Robot → Backend | STEP_RESULT | 1 | — |
| `result-acks` | Backend → Robot | RESULT_ACK | 1 | 86400 s |
| `cancels` | Backend → Robot | **CANCEL** | 1 | 10 s |
| `telemetry` | Robot telemetry → Backend | **TELEMETRY** | 0 | 5 s |

Exact ACL (also `deploy/mqtt/acl.example` and the Robot `ops/mqtt/broker/acl`); all other grants absent:

| Principal | Write | Read |
| --- | --- | --- |
| `hsmibot-backend-active` | commands, result-acks, cancels | command-acks, step-results, telemetry |
| `hsmibot-robot` | command-acks, step-results | commands, result-acks, cancels |
| `hsmibot-robot-telemetry` | telemetry | — |

Telemetry has its own principal and broker session so that a display-only process can never publish
receipts/results, read commands, or evict the command Gateway's username-bound session. The broker
entrypoint/preflight require exactly these three password records.

Against an old two-user ACL a Mosquitto 2.x broker refuses the `cancels` subscription; the FULL Gateway
then never becomes ready (fail closed). Backend only logs that its telemetry subscription was denied;
command receipts/results still require QoS 1 grants.

## CANCEL

```json
{"schemaVersion":1,"type":"CANCEL","robotId":"hsmibot","commandId":101,"workflowRunId":201,"stepRunId":301}
```

Exactly the six common fields: a CANCEL can only stop the identified execution, never create one.

Backend:

1. `POST /api/workflow-runs/{runId}/cancel` on a dispatched FULL navigation run stops the 50 ms renewal
   lease, commits RUNNING → RECONCILING (unchanged behavior), then — only after that commit — publishes
   CANCEL every 500 ms for at most 10 seconds while the MQTT wire is ready. A rolled-back cancel publishes
   nothing. Publication stops when the run's STEP_RESULT is committed. The schedule is in memory:
   CANCEL accelerates the stop, while the already-stopped renewal remains the safety mechanism (the
   Robot's 2-second Backend lease still revokes motion if every CANCEL is lost or Backend restarts).
2. A STEP_RESULT `FAILED` with `error:"CANCELED_BY_BACKEND"` for a navigation command whose run is
   RECONCILING commits StepRun/TaskRun/WorkflowRun **CANCELED**, then RESULT_ACK as usual. The same
   error while the run is still RUNNING (no Backend cancel) stays FAILED. Any other FAILED error after a
   cancel stays FAILED for review. SUCCEEDED can still win a cancel race. No CANCELED wire status exists.
3. Unsent (never dispatched) runs still cancel locally and publish no CANCEL. WAIT runs are unchanged.

Robot (FULL profile):

1. Validate strictly (exact fields, positive JSON-integer IDs ≤ 2^63−1, QoS 1, not retained). No
   execution authority, renewal or connection epoch is required: stopping is always permitted.
2. Durably insert a tombstone `(commandId, workflowRunId, stepRunId)` before the inbound PUBACK. A
   conflicting owner for the same commandId is rejected. Duplicates are idempotent.
3. RECEIVED/IN_FLIGHT command: zero the motor lease first, then request Nav2 cancellation, then commit
   the immutable `FAILED / output:null / error:"CANCELED_BY_BACKEND"` result and publish/retry it until
   RESULT_ACK like any other result. Terminal command: no change; its cached result is replayed.
4. CANCEL before COMMAND: the later COMMAND is durably received and ACKed, then immediately fails
   with `CANCELED_BY_BACKEND`; it is never dispatched.
5. Unlike hard faults (lease loss, graph loss, timeout), a Backend cancel does not latch the execution
   owner **if Nav2 confirms the goal cancellation and the worker exits**. The next command waits until
   then. An unconfirmed or failed Nav2 cancellation latches the fault exactly as before (restart the
   owned FULL components after inspecting residual goals).

## TELEMETRY

```json
{"schemaVersion":1,"type":"TELEMETRY","robotId":"hsmibot","bootId":"0123456789abcdef0123456789abcdef",
 "sequence":42,"sentAt":"2026-10-28T12:00:00.250Z",
 "pose":{"frameId":"map","x":1.234,"y":-0.5,"yaw":1.5708,"ageMs":120},
 "batteryMillivolts":7900,
 "navigation":{"armed":false,"faulted":false,"graphReady":true}}
```

| Field | Rule |
| --- | --- |
| `bootId` | 32 lowercase hex characters, new per telemetry process start |
| `sequence` | Positive integer, increments per publication within one boot |
| `sentAt` | RFC3339 UTC instant from the Robot clock (informational only) |
| `pose` | `null` or exactly frameId `map`, finite x/y within ±1000 m, yaw within ±π rad, ageMs 0..60000; from AMCL `/amcl_pose`, null when older than 5 s |
| `batteryMillivolts` | `null` or integer 1..65535 from `/ros_robot_controller/battery`, null when older than 30 s |
| `navigation` | `null` or exactly `armed` (motor bridge holds an execution lease), `faulted`, `graphReady` booleans from `/full/motor_status`, null when older than 1 s |

No other fields; unknown/duplicate keys, trailing JSON and out-of-range values are dropped. Stale values
are reported as `null`, never guessed. Telemetry never grants, renews or revokes execution authority.

Robot: `python3 -m robot_mqtt_gateway.telemetry --config <file> --run` (console script
`robot_mqtt_telemetry`) publishes every `period_seconds` (default 1 s) with clean start and session
expiry 0. Config template: `ops/mqtt/telemetry.json.example` (disabled). It subscribes only to the three
ROS topics above and publishes nothing on ROS; it does not affect FULL graph admission.

Backend: accepts telemetry only for the configured `MQTT_ROBOT_DATABASE_ID`. Within one `bootId` only
a higher `sequence` is accepted; a new `bootId` restarts the sequence. Latest state is kept in memory.
The robot row (`status` ONLINE/OFFLINE, `last_seen_at`, battery, last position) is written at most every
`MQTT_TELEMETRY_PERSIST_SECONDS` (10) and a `telemetry` history row every `MQTT_TELEMETRY_HISTORY_SECONDS`
(60). After `MQTT_TELEMETRY_ONLINE_SECONDS` (5) without telemetry the robot is OFFLINE. Only ONLINE/OFFLINE
(or null) statuses are replaced. `batteryLevel` is computed only when both `MQTT_BATTERY_EMPTY_MILLIVOLTS`
and `MQTT_BATTERY_FULL_MILLIVOLTS` are set from the measured pack; no default range is assumed.

| Method | Path | Result |
| --- | --- | --- |
| GET | `/api/robots/{robotId}/status` | `RobotStatus` for an ACTIVE member of the robot's House |
| GET | `/api/houses/{houseId}/robots/status` | `RobotStatus[]` for the House's robots |
| SSE | `/api/houses/{houseId}/workflow-events` | Event `ROBOT_TELEMETRY` with a `RobotStatus` JSON body (not replayed after reconnect) |

`source` is `MQTT` for in-memory telemetry or `DATABASE` when Backend has received none since start.

## Verification

Offline only; no broker, robot, ROS runtime or hardware was used.

- Backend `MqttCancelTelemetryTest` (13) plus the full suite: 545 run, 543 pass; the 2 errors are C8
  harness tests that need the external `-Dc8.robot-source` handoff directory (one still fails on the
  unchanged pinned C8 runbook text when pointed at the current Robot repository).
- Robot `test_cancel` (20) and `test_telemetry` (15) plus the gateway suite: 226 run, 220 pass; the 6
  errors are the existing Linux-only `pidfd_open` C8 observation tests. Broker 27/27, operations 159/159.
- Live broker ACL, Robot cancel timing and telemetry from real ROS topics remain to be verified on the Pi.
