# Robot Gateway Integration Contract — MQTT v1

Canonical machine schema: [mqtt-v1.schema.json](mqtt-v1.schema.json).
Existing JSON examples and Backend setup: [mqtt-transport.md](mqtt-transport.md).
This document specifies the Robot Gateway behavior; it adds no second schema or transport.
Scope: one robot, one canonical Backend database, exactly CONDITION / WAIT for **1 second**.

## Connection and authority

MQTT **5**, TLS on port 8883, verified broker certificate/hostname, separate username/passwords for
Backend and robot. No JWT, HTTP gateway secret, WSS or ROS messages on these topics. Use a broker DNS
name/IP present in its certificate SAN and reachable from each laptop; localhost means that laptop.
All messages use QoS **1**, retain **false**, UTF-8 JSON <=4096 bytes. Do not use a retained Last Will
on these topics. Broker sessions are transport state, not authority or proof of execution.

Default exact topic/ACL matrix (all other permissions denied):

| Topic | Type | Backend `hsmibot-backend-active` | Robot `hsmibot-robot` |
| --- | --- | --- | --- |
| `hsmibot/v1/robots/hsmibot/commands` | COMMAND | publish | subscribe |
| `hsmibot/v1/robots/hsmibot/command-acks` | COMMAND_ACK | subscribe | publish |
| `hsmibot/v1/robots/hsmibot/step-results` | STEP_RESULT | subscribe | publish |
| `hsmibot/v1/robots/hsmibot/result-acks` | RESULT_ACK | publish | subscribe |

Usernames above are nonsecret labels; provision passwords outside Git. There is exactly one authorized
command-producing Backend principal and one authorized credential holder/laptop at a time. No developer,
diagnostic or robot principal gets command-write permission. No wildcard grants or client-ID ACL patterns.
The [broker template](../deploy/mqtt/mosquitto.conf.example) uses authenticated username as session ID,
which limits that principal to one connection and prevents a different principal taking over its session.
Authorization still comes from credentials plus the exact [ACL](../deploy/mqtt/acl.example), never a chosen
client ID. This is not a distributed lease: sharing the active credentials can cause competing reconnects.

Backend handover: disable MQTT and stop the previous Backend, verify its disconnect, rotate the active
Backend password, disconnect any old authenticated sessions, then give the new laptop the sole active
credential. Verify ACL and one Backend connection before enabling it. Keep the same canonical DB and IDs.
Do not switch an existing robot/topic to a reset or different database: numeric IDs can collide with the
robot's durable journal. Such a move requires a separately agreed isolated topic namespace and journal
transition. `MQTT_TOPIC_PREFIX` is externally configurable, but any change must be made together in Backend,
Gateway and ACL; the table above is the integration default. There is no fleet protocol.

## Exact message fields

Every message requires these six fields, with no coercion:

| Field | Meaning |
| --- | --- |
| `schemaVersion` | JSON integer `1` |
| `type` | Exactly the message type in the topic table |
| `robotId` | String `hsmibot`, not the numeric Robot primary key |
| `commandId` | Positive JSON integer <=9223372036854775807; stable Backend command identity |
| `workflowRunId` | Positive JSON integer <=9223372036854775807; new WorkflowRun owning the command |
| `stepRunId` | Positive JSON integer <=9223372036854775807; StepRun owning the command |

Use a 64-bit/lossless JSON implementation; never turn IDs into strings or truncate them to 32 bits.
Every message has **only** the common fields plus the fields in its row below. Unknown fields, duplicate
JSON keys, trailing JSON, string/fractional IDs, wrong version/robot/type/topic are invalid. JSON null and
missing fields are different. No transport credentials or real personal data belong in payloads.

| Type | Additional required fields |
| --- | --- |
| COMMAND | `stepType:"CONDITION"`, `action:"WAIT"`, `input:{"duration_seconds":1}`, `expiresAt` RFC3339 UTC instant |
| COMMAND_ACK | `status:"RECEIVED"` |
| STEP_RESULT success | `status:"SUCCEEDED"`, `output:{"duration_seconds":1}`, `error:null` |
| STEP_RESULT failure | `status:"FAILED"`, `output:null`, `error` nonblank string <=256 Unicode code points |
| RESULT_ACK | `status:"ACCEPTED"` |

`input` and success `output` contain exactly the one integral `duration_seconds` field. Zero, fractional,
string, negative or values other than 1 are unsupported. No RUNNING/progress, command rejection/NACK,
CANCELED result, navigation or other action schema exists in v1. Do not invent extra message types/fields.
A valid execution failure uses STEP_RESULT FAILED. Invalid or expired commands do not report fake success.

## Robot implementation sequence

1. Subscribe only to commands and result-acks, QoS 1. Connect with a stable persistent session
   (cleanStart=false; session expiry 86400 seconds), resubscribe after reconnect, and reject retained
   deliveries. Backend subscriptions request retain-as-published and no retained replay; the dedicated
   Mosquitto configuration also disables retained messages globally. Clocks must be synchronized.
2. Fully validate COMMAND against the schema, exact authorized topic/robot and an expiry instant.
   For a **new** command, reject expired commands before execution. Ensure enough remaining time for the
   full one-second wait and result transit; if a valid command cannot be completed, report FAILED while
   still before its deadline. Backend independently checks its own absolute deadline when persisting results.
3. Before starting the wait or sending COMMAND_ACK, durably insert an execution record keyed by
   `(broker/topic namespace, robotId, commandId)` with the exact run/step/input/expiry fingerprint.
   Fsync/commit the journal. Conflicting reuse of the same command ID with different content is rejected.
   Never execute again merely because MQTT DUP is false or the packet ID/client ID changed.
4. Send COMMAND_ACK with the same three numeric IDs and robotId. It means accepted durable receipt;
   it does not finish the step. Backend may retransmit the same COMMAND every 5 seconds by default,
   even after receipt. Re-ACK duplicates and replay a cached result; do not restart the timer.
5. Execute WAIT using a monotonic timer for a full **1 second**, then durably store the immutable
   STEP_RESULT before publishing it. No ROS/hardware command is needed. If the Gateway restarts with an
   ambiguous in-progress journal record, do not blindly rerun or claim success: preserve the record and
   report a valid failure before expiry, or require reconciliation after expiry.
6. Publish the exact cached result on step-results and retry with bounded backoff (e.g. up to 5 seconds)
   after lost ACKs/disconnects, using identical content and IDs. A result may reach Backend before its
   COMMAND_ACK; Backend supports that order. A broker PUBACK is **not** RESULT_ACK.
7. Match RESULT_ACK against the journal's robot/command/run/step IDs, persist acknowledgement, and only
   then retire pending result retransmission. Keep dedupe tombstones until the namespace is retired.
   Never overwrite a successful result with a later failure. A duplicate cached result may be replayed
   after command expiry: Backend ACKs an identical result already committed before expiry. A result first
   arriving after expiry receives no application ACK and leaves Backend RECONCILING; preserve it for
   operator review instead of retrying forever or executing again. Bound the post-expiry retry window
   to the agreed session window (86400 seconds), then retain an unconfirmed journal record for review.

## Backend guarantees and rejection behavior

- Commands originate from committed DB rows. The dispatch state commits before publication; crashes
  recover the same command ID, payload and expiry from the durable outbox. HTTP polling/ACK and the
  backend WAIT executor cannot consume MQTT-owned commands, even after MQTT is disabled.
- Backend validates command transport, configured numeric robot mapping, command/run/step relationship,
  expiry and legal state transitions under a run lock. New queued runs must be explicitly started.
- StepRun output/status, context, TaskRun/WorkflowRun state, history and the terminal receipt/fingerprint
  commit atomically **before** RESULT_ACK and before inbound MQTT PUBACK. Thus ACCEPTED means durable
  Backend acceptance, not merely broker delivery. The ACK itself has no separate persistent outbox:
  it is reproducible from the committed result; Gateway result replay recovers a lost ACK.
- Identical terminal result redelivery is idempotent; conflicting results never replace the first.
  Wrong IDs/robot, unknown command, illegal state, bad schema, QoS !=1 and retained messages get no
  RESULT_ACK. Malformed/unauthorized messages are discarded; DB failures withhold MQTT PUBACK for redelivery.
- A newly arriving expired result gets no RESULT_ACK; dispatched expiry becomes RECONCILING. An expired
  unsent command cancels the waiting run. Cancel in Backend does not prove a physical robot stop.
  There is no MQTT rejection/error response topic in this slice. Use bounded diagnostics without secrets
  and operator review for rejected commands/results; do not guess new ACK statuses.

## Integration sequence and acceptance gate

1. Use the separately prepared MQTT PostgreSQL database, not WSS/G4. See the
   [migration decision and audit](flyway-v34-c41.md). Keep MQTT disabled until broker and Gateway are ready.
2. Provision the Raspberry Pi's separate nonprivileged broker from [deployment examples](../deploy/mqtt/README.md).
   Those files are templates; no container, broker or live Backend was started by C4.1.
3. Configure laptop URI, credentials, DB, numeric robot mapping, topic prefix and JVM truststore from
   external settings; see [.env.example](../.env.example). Use `-Duser.timezone=UTC`; optional mTLS uses JSSE
   keyStore settings. Keep hostname verification enabled. Never commit credentials/cert private keys.
4. Provision an eligible Account/House/robot and the explicit WAIT definition, then use the exact create,
   start and GET HTTP commands in [the Backend runbook](mqtt-transport.md#exact-staging-sequence-not-executed-by-this-task).
   Runtime IDs must be newly created by Backend, never inserted or updated by the Gateway.
5. After explicit approval to start live components, capture a new command/receipt/result/RESULT_ACK
   exchange and GET showing the new StepRun, TaskRun and WorkflowRun SUCCEEDED. Repeat with duplicate
   command/result, dropped result ACK, broker/Gateway/Backend reconnect and Backend restart. Prove one wait
   execution, immutable IDs/result and persistence before ACK. Negative tests must cover wrong credentials,
   robot publishing commands, second unauthorized Backend principal (even with the same client ID), retained
   messages, malformed IDs/payloads and expiry. Offline tests do not certify the real broker's ACLs or hardware.

Verification: C4.1 offline clean verify passed 213 tests; four dedicated PostgreSQL migration tests also
actually passed. The offline run skipped 154 opt-in tests (including those four); the other 150 PostgreSQL
tests were not run. Real Raspberry Pi broker/ACL/Gateway acceptance remains pending explicit startup approval.
