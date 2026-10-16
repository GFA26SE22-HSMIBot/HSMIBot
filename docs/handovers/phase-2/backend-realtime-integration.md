# Backend implementation guide — Realtime v1

Protocol status: **PROPOSED**. Behaviors below are CONFIRMED in Gateway at
`a9f6f31`; they are requirements for a compatible BE implementation, not proof
of an existing BE endpoint. Use [wire contract](realtime-gateway-contract.md),
[runtime schema](../../../ros2_ws/src/robot_gateway/robot_gateway/protocol/realtime-v1.schema.json)
and [complete JSON examples](examples/realtime.json). Preserve all required null
fields. Schema validation alone does not implement session/durability semantics.

## Server lifecycle

1. Accept robot-initiated WSS at the agreed URL (proposed path
   `/api/v1/robot/realtime`). Require Upgrade bearer authentication and exact
   `hsmibot.gateway.v1` subprotocol. Verify token scope/robot identity before
   accepting. Return 401/403 for auth failure; do not redirect to a login page.
2. Fence the previous connection and its command sender using a new session ID.
   Across BE processes, enforce single active ownership with an atomic lease or
   equivalent fencing mechanism. Never dispatch through a superseded session.
3. Receive `gateway.hello`. Correlate `connection.established` to hello.message_id,
   set authenticated_robot_id, version 1, expiry and `resume_required:true`.
4. Receive `session.resume`; atomically read committed cursor for that robot/stream.
   Reply `resume.accepted`, correlation_id=resume.message_id, current session ID,
   same stream, replay_from_seq=committed+1. Set allow_new_steps only after safety
   checks. Gateway accepts no commands during negotiation.
5. Process replay/events and heartbeat. Each negotiation receive defaults to 10 s;
   respond promptly. Persist commands before sending them; serialize step execution.
6. On link loss or lease expiry mark robot offline, invalidate session ownership,
   suspend new dispatch and reconcile command uncertainty. Do not mark a running
   step failed/canceled simply because the connection closed.

All server messages must use matching robot_id and current session_id after
establishment. Control messages have stream_id/seq=null; reliable event ACK carries
stream/seq inside payload. Full required field/type rules live in the runtime schema.

## Message handling matrix

| Type | Direction | BE action / correlation |
|---|---|---|
| gateway.hello | Robot -> BE | Authenticate installation/session; establishment correlates hello ID |
| connection.established | BE -> Robot | Version, authenticated identity, heartbeat/lease, expiry; new session |
| session.resume | Robot -> BE | Stream, local ACK cursor/highest seq and unresolved command summary |
| resume.accepted | BE -> Robot | Actual committed cursor and allow_new_steps; correlate resume ID |
| robot.heartbeat | Robot -> BE | Refresh presence lease and health; ACK its ID promptly |
| ack | Either | Receipt only; command decision or reliable event identity; never ACK an ACK |
| step.dispatch | BE -> Robot | Exact existing StepRequest in payload; correlation_id=null, deadline required |
| command.status | Robot -> BE | Durable publication-state evidence; correlation is dispatch/cancel ID |
| step.result | Robot -> BE | Durable original Agent result; correlation nullable; apply workflow transition once |
| step.cancel | BE -> Robot | New cancel ID, correlation points to original dispatch, deadline required |
| cancel.result | Robot -> BE | Durable cancel-handling result; correlate cancellation, not dispatch |
| zone.current | Robot -> BE | Replace latest snapshot, preserve observation timestamp; no reliable ACK |
| error | Either | Controlled code/retryable/ros_published; correlation can be null |

Heartbeat defaults: every 10 s, ACK timeout 10 s, two overdue ACKs cause reconnect.
Negotiated interval cannot be below configured minimum; schema caps it at 300 s.
Presence timeout must be >= two intervals (example 35 s at 10 s). BE owns actual
offline lease enforcement; Gateway does not use that field as an execution timer.
Heartbeat ACK uses stage=PERSISTED as the defined receipt marker, with no event
cursor; no requirement to store each heartbeat permanently. Ping/Pong alone does
not replace heartbeat ACK. `agent_readiness` is always UNKNOWN; `commands_ready`
is a Gateway gate, not an Agent idle/acceptance assertion.

Token rotation polls the private file (1 s default), tears down the session and
reconnects. Gateway blocks unchanged credentials after auth/permanent protocol
failure; BE must not expect endless retry with the same rejected token. Gateway
renews proactively within min(30 s, command TTL) of supplied token expiry by
requiring a changed credential; no refresh endpoint exists. TLS/proxy/config repair
may need an explicitly operated Gateway restart. Default reconnect is equal-jitter
backoff up to 60 s (first delay 0.5..1 s); stable connection resets backoff.

## Durable BE model — PROPOSED implementation

Use equivalent tables in the BE's chosen database; these are not ROS schema changes.

| Record | Required stored identity / constraints |
|---|---|
| Robot session | Single installation ID, fenced session/owner, expiry, last heartbeat, health |
| Command | Unique message_id, immutable content/hash excluding session_id, business execution IDs, parent cancel ID, timestamps/deadline, delivery evidence |
| Workflow attempt | Unique `(workflow_id,step_id)` for an actual execution attempt; business state distinct from delivery state |
| Received event | Unique `(robot_id,stream_id,seq)` and stable event message_id; original payload/correlation/time plus immutable-content comparison |
| Stream cursor | Unique `(robot_id,stream_id)`, contiguous durably committed sequence |
| Application delivery | Transactional notification/workflow outbox so replay cannot duplicate NOTIFY/business side effects |
| Latest zone | Payload + Gateway observation timestamp + BE receipt timestamp; not event history |

Event transaction:

```text
validate schema, session ownership and robot identity
begin transaction / lock robot stream cursor
if seq <= committed:
    verify stored immutable event identity/content; treat matching replay as duplicate
else:
    require seq == committed + 1
    insert event and apply idempotent business projection / application outbox
    advance committed cursor
commit durable transaction
send ACK identifying event message_id + stream_id + seq
```

Exclude session_id from immutable event comparison because replay binds to a new
session; preserve original event ID/sequence/time/payload/correlation. Unknown or
null correlation must be persisted and ACKed, then routed to reconciliation rather
than attached to an arbitrary workflow. Conflicting content/sequence is an incident;
do not advance cursor or silently overwrite it. Late contradictory terminal
results remain auditable evidence; do not regress business state by arrival order.
`error` response semantics are in the wire contract; retryable=true reconnects,
permanent error blocks unchanged credential. Errors themselves are not reliable events.

Gateway sends one reliable event at a time, up to five sends per connection before
reconnect/resume. Event retries are allowed indefinitely across reconnects while
retained; there is no dead-letter removal of unacknowledged events. BE storage must
survive its own restart. Mock `events`/`cursors` dictionaries are not that storage.

Resume cursor may be behind local last_backend_acked_seq if retained history still
exists: replay is intentional. Gateway rejects a cursor beyond highest_created_seq,
wrong stream, or below its pruned prefix. Do not claim uncommitted data is durable
to skip a gap. A new stream after lost/replaced robot state is an incident requiring
command reconciliation, not permission to replay old commands. Coordinate BE backup
and dedup retention with operator ACK-prefix pruning (default age one day).

## Dispatch and cancellation semantics

Send exact frozen payload fields: workflow_id, step_id, type, action, params.
All are required; params is an object. Use canonical names from the existing action
allowlist, and Phase 1 parameter validation already handed over. WSS schema only
checks params is an object; it does not validate each action's business parameters.
Never send NOTIFY, LOG_EVENT or PUSH_ALERT to Robot Agent. WSS adds no Agent fields.

Use execution-unique workflow/step IDs (max 512 chars, no leading/trailing whitespace
or controls), opaque ASCII transport IDs <=128 chars, UTC timestamps, expires_at.
Default authorization lifetime <=30 s; future timestamps beyond 30 s skew are
rejected; expiry is checked again before intent/publication. Regenerate timestamps
for live tests, not for retransmission of the same command. Same ID may change only
session_id; changing timestamp/deadline/content yields ID_CONFLICT. Do not extend
an old authorization by editing its expiry.

Gateway persists a decision then ACKs command_state. Even REJECTED decisions are
ACKed; inspect that state/error. Identical duplicates receive stored state and
are never queued again. A lost ACK permits retransmitting identical content to
discover its state; it never authorizes another execution. Parse/session failures
can have error with null correlation, so reconcile via immutable command journal.

| Observed state | Meaning / BE policy |
|---|---|
| RECEIVED | Durable receipt, not attempted; no execution success |
| PUBLISH_INTENT | Durable intent; ROS publication may occur |
| PUBLISHED | ROS publish returned; acceptance UNKNOWN |
| RESULT_OBSERVED | Corresponding original result persisted; inspect its status |
| NOT_PUBLISHED | Proven unattempted before intent; fresh explicit authorization may reuse the business pair |
| DELIVERY_UNCERTAIN | May have executed; freeze automatic retries and dependent workflow progression |
| REJECTED | Rejected submission, no publication for that decision; repair validation/authorization |

Gateway emits publication transitions as command.status. Terminal result ingestion
updates its command record and sends step.result/cancel.result; it does **not** emit
an additional RESULT_OBSERVED command.status. BE must derive that evidence from the
result. A result can arrive before a late publication observation. Do not require
PUBLISHED to precede accepting a legitimate original result.

Cancel uses a fresh ID, parent dispatch correlation and exact workflow_id/step_id.
Parent must remain locally unresolved and match both IDs. One potentially published
cancel is permitted per attempt; rejected/NOT_PUBLISHED cancel can be freshly
authorized. Cancel success acknowledges handling only. Await terminal StepResult
before declaring execution stopped; cancellation is not universal across actions.

## Uncertainty runbook and hard boundary

1. Persist disconnect/uncertainty evidence and pause new step dispatch. Retain original
   command ID and business IDs; notify an authorized operator through BE/FE.
2. Resume event replay and look for genuine terminal StepResult. A late result can
   resolve the local dispatch. Do not synthesize Agent evidence.
3. If appropriate and explicitly authorized, request one cancellation targeting the
   unresolved attempt; inspect CancelResult and still await terminal StepResult.
4. If no trustworthy terminal evidence exists, keep the execution blocked and
   escalate. There is no implemented reconcile/reset API or safe automatic replay.

BE business-state reconciliation alone cannot clear Gateway's unresolved record.
`allow_new_steps` is negotiated only at resume; it is not a mutable control message.
Changing false -> true requires another connection/resume and still cannot bypass
the local unresolved-step guard. Do not erase SQLite, reuse IDs, or create fresh
execution IDs to disguise retry. A recovery extension needs separate design/review.

See decision D07 in [handover](integration-handover.md). The ROS boundary is trusted,
not cryptographically authenticated here; exclusive request ownership and initial
idle state remain deployment prerequisites. Result correlation uses frozen business
IDs, not a cryptographic Agent acceptance token.
