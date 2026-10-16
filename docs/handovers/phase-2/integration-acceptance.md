# Staged BE/FE E2E acceptance plan

Current baseline: merge `5813f4e`, exact source tree
`bd88573d61a58f51b5a6450aa5627cb7890780cf`. Fresh isolated integration regression
recorded **603 PASS, 0 FAIL, 1 SKIP**, including 307 Gateway tests, and two package
builds. This is a staged acceptance plan, **not production E2E certification**.
Historical 248/307 results and current evidence are retained in
[test-evidence](test-evidence.md). Physical and production Backend/browser E2E
remain unverified. Each stage requires the previous gate and named evidence owner;
record actual pass/fail/blocked, commit/config versions, date and environment.

## Common controls and evidence

Use synthetic fixtures and dedicated temporary journals/accounts/storage. Initial
ROS work must use Fake Agent, ROS_DOMAIN_ID=199, ROS_LOCALHOST_ONLY=1 and
ROBOT_GATEWAY_ISOLATED_TEST=1. Confirm there is no real Agent or hardware on that
domain. Early transport stages use a Fake Agent, never a production Agent process.
The separately enumerated complete Agent pytest suite uses inspected fake/injected
adapters and isolated test nodes; that is not production bring-up. Do not restart existing
services or change production settings as part of this plan.

Archive redacted message IDs/stream/seq, DB cursor and object checksums, Fake Agent
publication counts, HTTP statuses, timestamps, build/test reports and browser
observations. Do not archive credentials, signed URL secrets or personal captures.
Fault injection/crashes use test instances only. Real hardware needs separate
explicit approval, operator safety procedure and bounded single-robot scenario.

## Stage 0 — agreement and offline conformance

Owners: BE + FE + Robot. Sign off D01–D18 in [handover](integration-handover.md) or
record an explicit blocked scope. Validate complete WSS examples against the runtime
schema and parser, media metadata/receipt against source and doc schema, and FE
projection against its PROPOSED schema. Replace illustrative command timestamps in
live tests. Exit: no disagreement on IDs, ACK transaction, uncertainty or media keys.

Review all 11 routable type/action pairs in the [action catalog](robot-action-catalog.md)
and [request examples](examples/robot-actions.json), including unsupported modes,
local context requirements, cancellation limits and Backend-owned NOTIFY rejection.
Do not treat generic params object validation as action/business validation.
Current documentation validation runs offline with existing Python libraries;
it opens no socket, journal, ROS node, camera or service. Schema-only validation
does not exercise TLS, semantic sessions or durability. See evidence record.

## Stage 1 — existing Gateway + mock BE

Owner: Robot/QA. Current gate PASSED against the exact tree committed in `5813f4e`:
Agent 270 PASS/1 existing copyright SKIP; Media 143 PASS; M4 105 PASS; M5 59 PASS;
Vision 26 PASS; total 603 PASS/0 FAIL/1 SKIP. Gateway alone remains 307 PASS with
zero skips. Agent flake8/pep257 passed with two dependency deprecation warnings.
Both robot_agent and robot_gateway built into separate temporary build/install/log
paths. Installed schema/config/entrypoint and example checks passed.

For later changes rerun the existing inspected suites using the commands/evidence
in test-evidence.md, existing development venv, domain 199, localhost and temporary
state; do not install dependencies implicitly. Stop on unexpected participants or
device access. Exit: regressions pass and frozen runtime trees remain unchanged.

Existing loopback mocks prove client behavior, not real BE durable storage/session
fencing or real browser playback. Do not substitute mock dictionary state for BE
restart acceptance.

Separate M5 evidence: operator-reported eight synthetic full-size WSS stress
scenarios PASS, covering 373x459/512x512/1024x1024 grids, multi-chunk equality/SHA,
ACK/retry/reconnect/priority behavior. These eight are not part of the 603 pytest
passes. The isolated saved-map Map Server check is another evidence class; it
does not establish physical pose/TF/path, boundary enforcement or navigation safety.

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

M5 staging additions (Robot + BE/QA): negotiate map_zone_v1 only after M4 resume;
verify metadata/chunk/final commit-before-ACK, exact decompressed occupancy/hash,
bounded decompression/chunk queues, lost/duplicate/final ACKs, interrupted transfer
and latest-map replacement without corrupt assembly. Demonstrate BE durable storage
after restart; mock in-memory indices are insufficient. Preserve M4 event priority
without promising hard realtime latency. Verify fresh/stale/unavailable pose/path,
bounded actual trail and rotated origin transforms. Export the actual read-only
World Model, test proposal conflicts/dedup/restart, and assert every staged decision
remains STAGED_NOT_ACTIVE/activation BLOCKED. No map or zone activation is allowed.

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

M5 FE additions: check map dimensions/origin/yaw and Y-axis transform, unknown
rendering, robot heading, planned versus actual path, stale cache and map/version
switches. Use BE-authorized data only. Editor success means staged, never applied.
Show the [map-policy/boundary limits](navigation-map-limitations.md); an overlay
or accepted draft polygon is not deployed geofence enforcement.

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
defect link and approval. Stage 1's fresh integration result is recorded above,
separate from historical milestone results. Stages 2–5 remain NOT RUN by this
handover task; the production BE/FE contract is still PROPOSED.
