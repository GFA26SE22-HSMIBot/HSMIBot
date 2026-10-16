# M4 realtime gateway — hsmibot.gateway.v1

Status: implementation in this repository; protocol and endpoint remain PROPOSED
until Backend agrees. Tests use a mock WSS service and a Fake Agent. Production
Backend, browser, hardware and operational deployment are not verified.

Backend implementation algorithms and current recovery limits are detailed in
[backend-realtime-integration.md](backend-realtime-integration.md). Complete
additional envelope cases are in [examples/realtime.json](examples/realtime.json),
checked against the unchanged runtime schema/parser. See the
[handover kit](integration-handover.md) for ownership and decisions requiring agreement.

## Ownership and endpoint

Exactly one robot. Backend owns Workflow Executor, durable workflow/business state,
validation/authorization, sequencing, branching, LOG_EVENT and PUSH_ALERT. Gateway
transports messages and bridges the frozen ROS interfaces. FE talks to Backend.
M4 introduces no fleet registry, new Step Type or map lifecycle. The separately
negotiated optional [M5 extension](map-zone-contract.md) preserves this base contract.

Proposed endpoint PATH: `/api/v1/robot/realtime`. Actual hostname is unconfirmed;
configuration ships no URL. Only `wss://` is permitted. WebSocket subprotocol:
`hsmibot.gateway.v1`. Both sides must negotiate this exact subprotocol.

Upgrade authentication:

```http
Authorization: Bearer <private-file-credential>
Sec-WebSocket-Protocol: hsmibot.gateway.v1
```

Backend validates robot identity and scope before accepting the upgrade, maintains
one active session for the robot, and invalidates old sessions. Return 401/403 for
invalid/revoked credentials. Never put tokens in a URL or message body. Gateway
verifies TLS/hostname, disables implicit proxies and compression, and rejects all
HTTP redirects without following them. Credentials are owner-only regular files,
reread on connection and during the session. Token changes trigger a fresh
connection; expiry/invalid credentials block attempts with that unchanged token.
Certificate/configuration/protocol repair can require an approved process restart;
there is no refresh-token API invented here.

## Machine contract and examples

The installed package includes:

- `robot_gateway/protocol/realtime-v1.schema.json`: Draft 2020-12 schema used by
  runtime validation, including message-specific payloads.
- `robot_gateway/protocol/realtime-v1.examples.json`: complete examples for every
  message type, tested against that schema. Timestamps/IDs are illustrative;
  Backend must generate current timestamps and globally unique message IDs.

Common envelope (example StepResult):

```json
{
  "protocol_version": 1,
  "message_id": "event-041",
  "type": "step.result",
  "robot_id": "hsmibot",
  "session_id": "session-001",
  "timestamp": "2026-10-16T08:00:00Z",
  "correlation_id": "command-001",
  "stream_id": "outbox-001",
  "seq": 41,
  "expires_at": null,
  "payload": {
    "workflow_id": "run-001", "step_id": "capture-001",
    "status": "SUCCEEDED",
    "output": {
      "action": "CAPTURE_MEDIA", "mode": "SNAPSHOT",
      "file_path": "/home/ubuntu/ros2_ws/media/sample.jpg", "media_id": "sample",
      "width": 32, "height": 32, "size_bytes": 647,
      "encoding": "jpeg", "topic": "/aurora/rgb/image_raw"
    },
    "error": null
  }
}
```

All common fields are required, including null fields. Message IDs/session IDs/
stream IDs are opaque ASCII identifiers, maximum 128 characters; use UUIDs in
production. robot_id is the configured single installation identity. Session ID
binds messages to the current authenticated connection. Changing identity against
an existing realtime journal is rejected.

Reliable events have a persistent stream_id and increasing seq. Control messages,
commands and zone snapshots use null stream_id/seq. UUID, sequence, original
observation timestamp, payload and correlation survive event retries/restart.
Only connection session metadata changes on replay. Timestamps are UTC and mean
Gateway observation/envelope creation, not Agent execution or camera capture time.

UTF-8 wire messages are <=64 KiB. Parsing rejects binary frames, duplicate JSON
keys, unpaired surrogates, nonfinite/oversized numbers, depth >16 and complexity
>4096 JSON nodes. Known envelope/payload properties are strict. Step params,
result.output and cancellation.data retain their existing arbitrary JSON objects
within these resource limits. No original ROS result is rewritten.

## Lifecycle messages

The following compact examples show type/payload projections; add the full common
envelope on wire. The examples file contains complete valid envelopes.

Gateway hello follows authenticated upgrade; session_id is null:

```json
{"type":"gateway.hello","payload":{"auth_method":"bearer_header","supported_protocol_versions":[1],"boot_id":"boot-001","outbox_stream_id":"outbox-001","capabilities":["step","cancel","current_zone"]}}
```

Backend correlates its establishment response to that hello message ID:

```json
{"type":"connection.established","payload":{"protocol_version":1,"authenticated_robot_id":"hsmibot","heartbeat_interval_seconds":10,"presence_timeout_seconds":35,"token_expires_at":"2026-10-16T09:00:00Z","resume_required":true}}
```

Gateway checks identity/version and requires heartbeat timing at least as relaxed
as configured. Backend presence timeout must be >= two heartbeat intervals.
Gateway then sends session.resume and accepts no commands before resume completes.

```json
{"type":"session.resume","payload":{"stream_id":"outbox-001","last_backend_acked_seq":40,"highest_created_seq":43,"unresolved_commands":[{"command_id":"command-001","state":"DELIVERY_UNCERTAIN","workflow_id":"run-001","step_id":"capture-001"}]}}
```

```json
{"type":"resume.accepted","payload":{"stream_id":"outbox-001","backend_committed_through_seq":40,"replay_from_seq":41,"allow_new_steps":false}}
```

Resume response correlation_id must identify the resume request. Reconcile using
Backend's DURABLY committed contiguous sequence, not an in-memory receive counter.
Gateway rejects wrong streams, impossible future cursors, invalid replay cursors
and history older than the pruned prefix. These become RESUME_GAP; new commands
remain disarmed. At most 64 unresolved commands are summarized; exceeding this
fails closed rather than silently omitting state. Normal single-step operation
has at most a dispatch and one associated cancellation unresolved.

Heartbeat (default every ten seconds):

```json
{"type":"robot.heartbeat","payload":{"gateway_state":"ONLINE","commands_ready":false,"agent_readiness":"UNKNOWN","outbox_pending":3,"media_upload_enabled":false,"storage_fault":false}}
```

Backend ACKs each heartbeat. Two overdue ACKs trigger reconnect; Backend's proposed
presence lease is 35 seconds. Ping/Pong supplies an additional transport check.
Transport ONLINE is not proof of Agent readiness/idle state or execution success.
Gateway does not cancel or stop Agent execution automatically on network loss.

## Commands and frozen ROS payloads

Step dispatch; expires_at is required in the envelope:

```json
{"type":"step.dispatch","payload":{"workflow_id":"run-001","step_id":"capture-001","type":"EXECUTE_ACTION","action":"CAPTURE_MEDIA","params":{"mode":"SNAPSHOT"}}}
```

Only payload is published to `/robot_agent/step_request` as std_msgs/String JSON.
No message ID, version or timestamp is added to the frozen StepRequest. Require
explicit workflow_id and canonical existing type/action names. Preserve params.
Gateway accepts existing NAVIGATE, SENSE_AND_DETECT, CONDITION, COMMUNICATE and
EXECUTE_ACTION actions; it rejects NOTIFY/LOG_EVENT/PUSH_ALERT before publication.
Backend still performs business/parameter authorization; Agent still validates
and executes its own existing actions.

Commands have a maximum proposed authorization lifetime of 30 seconds, with a
30-second configurable clock-skew allowance. Expiry is checked at receipt, durable
intent and immediately before publication. Deadline limits authorization to
publish, not the duration of an already executing step.

Cancel command, with correlation_id pointing to the original dispatch command:

```json
{"type":"step.cancel","payload":{"workflow_id":"run-001","step_id":"capture-001"}}
```

Only these two payload fields enter `/robot_agent/cancel_request`. The stored
parent command must match the business identifiers and remain unresolved. One
cancellation publication is permitted per execution attempt. New cancel transport
IDs cannot bypass that guard. This avoids inventing correlation absent from the
frozen CancelResult. NOT_PUBLISHED/rejected cancellations can receive a new,
explicit authorization; potentially published cancellations are never replayed.

Actual cancel result, correlated to the cancellation command when established:

```json
{"type":"cancel.result","payload":{"workflow_id":"run-001","step_id":"capture-001","success":false,"message":"Cancellation is not supported for this step type","data":{}}}
```

The example reflects file-capture cancellation limitations. Navigation and
COMMUNICATE use their existing cancellation handling. success=true acknowledges
a request, not final termination; Backend must await the corresponding StepResult.

StepResult payload is exactly the existing workflow_id/step_id/status/output/error
object. Forward SUCCEEDED, FAILED, CANCELED and other declared statuses. Invalid
request results can have null IDs: retain them with correlation_id=null. Results
outside the known journal are explicitly uncorrelated. Do not infer a command ID
from media filenames. Repeated identical correlated payloads are collapsed while
retained; conflicting late outcomes remain evidence and never downgrade the local
RESULT_OBSERVED state. Backend must reconcile contradictory terminal evidence,
not overwrite business state based only on arrival order.

Current zone:

```json
{"type":"zone.current","payload":{"map_id":"map_classroom_2","zone_id":null,"zone_name":null,"x":1.2,"y":2.4}}
```

Zone snapshots have no reliable-event sequence/ACK. Coalesce before persistence,
keep one latest SQLite snapshot, and send at most once per second. Preserve its
Gateway observation timestamp after reconnect, so Backend can mark old data stale.
No frame_id, source timestamp, yaw, map image or path is fabricated. Those are M5.

## ACKs, states and deduplication

Gateway ACK after a durable command decision:

```json
{"type":"ack","payload":{"acked_message_id":"command-001","stage":"PERSISTED","command_state":"RECEIVED"}}
```

A rejected/duplicate command returns its recorded state; this ACK never means
robot execution success. Backend persists command IDs and original immutable
content before sending. Same ID with different timestamp/deadline/payload/type/
correlation is ID_CONFLICT; current session_id may change after reconnect.

Reliable event ACK from Backend:

```json
{"type":"ack","payload":{"acked_message_id":"event-041","stage":"PERSISTED","stream_id":"outbox-001","seq":41}}
```

ACK correlation_id equals acked_message_id. Backend must atomically persist event,
sequence and deduplication record BEFORE ACK. Gateway starts with one reliable
event in flight, preserving contiguous order. Lost ACKs replay the same event ID
and seq. Default: five attempts per connection, then reconnect/resume; no silent
removal of unacknowledged events. ACK messages are never ACKed. Heartbeats use the
same PERSISTED marker as an application receipt; they have no durable event cursor.

Publication status is a separate reliable event:

```json
{"type":"command.status","payload":{"command_id":"command-001","state":"PUBLISHED","agent_acceptance":"UNKNOWN","error":null}}
```

Command states:

| State | Meaning |
|---|---|
| RECEIVED | Validated and journaled; not yet attempted |
| PUBLISH_INTENT | Intent committed before ROS publish |
| PUBLISHED | ROS publish returned; Agent acceptance remains unknown |
| RESULT_OBSERVED | Corresponding Agent result observed and persisted |
| NOT_PUBLISHED | Received command invalidated before publication intent |
| DELIVERY_UNCERTAIN | Publication may have happened; reconciliation required |
| REJECTED | Recorded validation/policy rejection; no publication |

On disconnect/restart, RECEIVED becomes NOT_PUBLISHED; PUBLISH_INTENT/PUBLISHED
become DELIVERY_UNCERTAIN. Terminal states never regress. If intent commits but
publication is then prevented by expiry/disarming, conservatively record uncertain
rather than infer execution. No command journal row is replayed automatically.

Business deduplication uses `(workflow_id,step_id)` for a unique execution attempt
as well as immutable transport IDs. An unresolved step blocks another dispatch;
an executed/uncertain pair cannot be reused under a fresh message ID. A pair can
receive a fresh authorization only when its previous dispatch is proven
NOT_PUBLISHED. Backend must provide execution-unique IDs; it must not use a
reusable workflow-definition ID in place of an execution identity.

DELIVERY_UNCERTAIN requires Backend/operator investigation. Allow a newly
authorized cancellation targeting the unresolved attempt under the one-cancel
rule, or await Agent evidence. Never interpret disconnect, missing result, timeout,
or publish return as proof that execution did not happen. No API can atomically
commit SQLite and ROS publication or reconstruct a missed volatile ROS event.
Agent restart also loses its in-memory workflow context; no rehydration is claimed.

There is no implemented reconcile/reset message or CLI. Without genuine terminal
Agent evidence, a local DELIVERY_UNCERTAIN dispatch keeps the global step guard
blocked; Backend-only state changes or allow_new_steps=true do not clear it.
Escalate missing-evidence recovery for separate design/review. Terminal result
ingestion sends the original result event and updates the local command record;
it does not emit an additional RESULT_OBSERVED command.status event.

## Errors and Backend obligations

```json
{"type":"error","payload":{"code":"BACKEND_OWNED_ACTION","retryable":false,"ros_published":false}}
```

Important codes: INVALID_ENVELOPE, STALE_SESSION, COMMAND_EXPIRED,
INVALID_COMMAND_DEADLINE, ID_CONFLICT, EXECUTION_ID_REUSED, STEP_UNRESOLVED,
COMMANDS_DISABLED, SESSION_NOT_ARMED, TARGET_NOT_ACTIVE, CANCEL_ALREADY_SUBMITTED,
QUEUE_FULL, GATEWAY_NOT_READY, INVALID_ACK, ACK_SEQUENCE_GAP, RESUME_GAP,
BACKEND_OWNED_ACTION and DELIVERY_UNCERTAIN. Additional parser/negotiation codes
are bounded uppercase diagnostics. No raw body/header/credential is echoed.
ros_published refers to this rejected submission, not a claim about an older
same-ID command; inspect the recorded command state for authoritative uncertainty.

Backend errors with retryable=true trigger bounded reconnect; permanent errors
pause until credential/configuration repair. Three invalid protocol messages in
one connection close/block it. Persistent queue failures disarm publication and
surface diagnostics; no ACK asserts a failed persistence operation succeeded.

Backend must implement: authenticated WSS/session ownership, the schema and
negotiation, durable event ACK/deduplication, durable command storage, unique
execution identities, deadlines/clock policy, heartbeat/offline status, resume
cursors and retention coordination, explicit uncertain-delivery handling, workflow
orchestration and NOTIFY, and authorized FE updates. The control channel carries
neither file binaries nor MJPEG; Media v1 HTTPS and future relay contracts remain
separate. Robot-local paths are private metadata, not browser URLs.
