# Staged BE/FE E2E acceptance plan

This is a plan, **not new E2E evidence**. Historical 248-test/build evidence is in
[test-evidence](test-evidence.md). Hardware and production Backend/browser testing
remain unverified. Each stage requires the previous gate and named evidence owner;
record actual pass/fail/blocked, commit/config versions, date and environment.

## Common controls and evidence

Use synthetic fixtures and dedicated temporary journals/accounts/storage. Initial
ROS work must use Fake Agent, ROS_DOMAIN_ID=199, ROS_LOCALHOST_ONLY=1 and
ROBOT_GATEWAY_ISOLATED_TEST=1. Confirm there is no real Agent or hardware on that
domain. Never import/start Robot Agent for early stages. Do not restart existing
services or change production settings as part of this plan.

Archive redacted message IDs/stream/seq, DB cursor and object checksums, Fake Agent
publication counts, HTTP statuses, timestamps, build/test reports and browser
observations. Do not archive credentials, signed URL secrets or personal captures.
Fault injection/crashes use test instances only. Real hardware needs separate
explicit approval, operator safety procedure and bounded single-robot scenario.

## Stage 0 — agreement and offline conformance

Owners: BE + FE + Robot. Sign off D01–D14 in [handover](integration-handover.md) or
record an explicit blocked scope. Validate complete WSS examples against the runtime
schema and parser, media metadata/receipt against source and doc schema, and FE
projection against its PROPOSED schema. Replace illustrative command timestamps in
live tests. Exit: no disagreement on IDs, ACK transaction, uncertainty or media keys.

Current documentation validation runs offline with existing Python libraries;
it opens no socket, journal, ROS node, camera or service. Schema-only validation
does not exercise TLS, semantic sessions or durability. See evidence record.

## Stage 1 — existing Gateway + mock BE

Owner: Robot/QA. Rerun existing package tests in an already provisioned isolated
environment using the commands in test-evidence.md; do not install dependencies
implicitly if missing. Expected committed baseline: 248 pass, zero fail/skip,
including 143 Media and five Fake Agent ROS cases. Build only Gateway to separate
temporary build/install/log paths. Exit: baseline passes and no Phase 1 diff.

Existing loopback mocks prove client behavior, not real BE durable storage/session
fencing or real browser playback. Do not substitute mock dictionary state for BE
restart acceptance.

## Stage 2 — actual staging BE + Gateway, synthetic ROS/files

Owners: BE + Robot/QA. Use actual BE code and staging DB/object store with synthetic
results/files; commands target isolated Fake Agent only. Enable realtime first with
commands false, then explicitly arm only the Fake Agent stage. Keep production off.

| ID | Test | Required observable pass condition |
|---|---|---|
| RT01 | Valid/invalid/expired/revoked token, missing subprotocol, untrusted/wrong-host TLS, redirect | Valid auth negotiates/resumes; failures never publish, no redirect target contact or secret leakage |
| RT02 | Two BE instances/connections claim robot | Exactly one fenced session can issue commands; old session rejected |
| RT03 | Heartbeat ACK loss, BE socket/lease loss, rotation | Bounded reconnect; BE offline state after agreed lease; changed credential restores auth; no command replay |
| RT04 | Lose reliable-event ACK after durable BE commit; restart BE | Same event ID/seq, one business effect, committed cursor survives restart |
| RT05 | Resume behind retained cursor, wrong/future/pruned cursor | Retained replay dedups; invalid history blocks commands without fabricated cursor |
| RT06 | Duplicate command; changed body/expiry; fresh ID same attempted business pair | One Fake ROS publish; conflict/reuse rejected; no second execution |
| RT07 | Crash Gateway at RECEIVED, intent, publish-return before result | RECEIVED -> NOT_PUBLISHED; intent/published -> DELIVERY_UNCERTAIN; zero recovered auto-publications |
| RT08 | Expired/stale-session command, NOTIFY/LOG_EVENT/PUSH_ALERT | No ROS publication; durable rejection or controlled protocol error |
| RT09 | Original SUCCEEDED/FAILED/CANCELED, null/unmatched IDs and late conflicting result | Payload preserved; only legitimate association; auditable contradictions, no silent state regression |
| RT10 | Cancel success/failure, duplicate/new cancel ID, late terminal result | One permitted cancel; parent stays unresolved until terminal StepResult; unsupported cancel is not termination |
| RT11 | Zone burst/offline snapshot | Bounded coalescing, one latest value, original observation age shown after reconnect |
| RT12 | Full journal, worker queue overflow, shutdown during intent | Disarm + health/error; no false durable ACK or post-restart replay; accepted work drains |
| ME01 | JPEG and mp4v uploads, WSS result before/after upload | Exact hash/size, one private original each, correct workflow association in either order |
| ME02 | Drop HTTP response after commit; concurrent same-key uploads; BE/object/DB restart boundaries | Same receipt/asset for identical replay, no successful receipt for missing object; recovery repairs staging |
| ME03 | Same key different content/metadata, bad size/type/checksum | 409 conflict or agreed rejection; no replaced original or new duplicate asset |
| ME04 | 401/403, 408/429/5xx, malformed/oversized receipt, slow transfer | Exact retry/permanent classification and unchanged attempt/key budget; no credential/response-body leakage |
| ME05 | Traversal/symlink/replacement/missing/oversized media | No unsafe file transfer; explicit reconciliation, no invented metadata |
| ME06 | STREAM result | No file-upload job/request; original result forwarded; relay remains separately controlled |
| ME07 | Derivative failure/restart/retry, Range and authorization | Original remains stored; processing state accurate; durable jobs recover; authorized 206 seek, denied unauthorized access |

RT07/RT12 need controlled test hooks/processes or a harness; do not crash the running
robot container. For irretrievable uncertain state, demonstrate continued blocking
and escalation, not a fake successful reset. Exit: BE transaction and restart
evidence, one-execution counts, object hashes and all blocking defects resolved.

## Stage 3 — staging FE + actual staging BE, synthetic robot

Owners: FE + BE/QA. Test actual application routes/auth in target browsers.

| ID | Scenario | Pass condition |
|---|---|---|
| FE01 | Dispatch receipt/publish/result and browser refresh | Delivery/execution separate, original status preserved, no browser-triggered replay |
| FE02 | Uncertain command and acknowledged cancel | Reconciliation required; no blind retry; cancel ACK never shown as terminal CANCELED |
| FE03 | Browser network loss vs robot offline/degraded, stale zone | Separate indicators, correct last-seen/age, refetch restores authoritative state |
| FE04 | Gallery pagination, early/late upload, processing fail | Stable asset association, awaiting confirmation rather than fake upload percent/failure |
| FE05 | JPEG, mp4v original and derivative playback/seek | Correct thumbnail/poster/download behavior; supported playback and Range; graceful unsupported original |
| FE06 | Expired URL, denied/deleted asset, auth expiry | Bounded refetch/reauth, no unauthorized data exposure or retry storm |
| FE07 | Duplicate/out-of-order application events, reconnect | Idempotent invalidation/refetch, no lost business state or repeated cancel commands |
| FE08 | Live disabled/unreachable/stale, panel close/open, slow viewer | Honest freshness/unavailable states, bounded retry/resources, session-authenticated relay only |

Live tests initially use synthetic upstream frames. A tailnet camera check is not
authorized by this plan. Exit: screenshots/test reports, access-control evidence
and browser matrix; routes/schemas signed off by BE/FE.

## Stage 4 — approved physical single-robot staging E2E

Owners: Robot operator + BE + FE/QA. Separate explicit hardware approval required.
Reverify Docker mounts/UID/media/state persistence, approved credentials, dependency
interpreter, initial Agent idle and sole writer. Execute only the approved bounded
workflow through BE -> Gateway -> existing Agent -> result -> upload -> storage ->
processing -> FE. Verify JPEG/MP4 and live source only when separately authorized.
Do not infer permission for motor/navigation/sensor/audio actions from this document.

Collect actual hardware outcomes, power/network/load impacts and resource coexistence
without conflating them with mock results. Stop/escalate uncertain execution; never
repeat a physical action to hide a missing result. Exit: explicit physical evidence
and owner sign-off; no HARDWARE E2E PASS until this stage actually succeeds.

## Stage 5 — production readiness review

Owners: release/operator + BE + FE + Robot. Confirm all decisions, scope/rollback,
token rotation/revocation, TLS/proxy behavior, storage privacy/retention, backups,
capacity alerts and on-call uncertainty procedure. Production enablement needs its
own authorization; keep shipped defaults false. Rollback stops/disables only the
Gateway/BE integration under approved supervision, preserves journals/media and
does not automatically stop Agent execution. Review consequences before rollback.

Evidence template per case: ID, status PASS/FAIL/BLOCKED/NOT RUN, owner/date, robot/BE/FE
commits, redacted config/environment, inputs/IDs, expected/actual, evidence location,
defect link and approval. Current stages 1 historical evidence only; stages 2–5
are NOT RUN by this handover task.
