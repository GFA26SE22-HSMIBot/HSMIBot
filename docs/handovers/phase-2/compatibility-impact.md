# Compatibility impact

## Changes Since Phase 1

All Phase 2 changes are confined to `ros2_ws/src/robot_gateway/` and
`docs/handovers/phase-2/`. M0–M3 added those files; M4 extends the same package.
No Phase 1 source/tests, Dockerfile, existing robot launch file, Git ignore file,
or startup script was modified.

| Existing behavior | Phase 2 behavior | Impact / migration |
|---|---|---|
| Existing Step Types/Actions | Identical | None |
| StepRequest/StepResult schemas | Identical | No BE/FE workflow-contract migration |
| Existing topic names/types | Identical; one new result subscriber | Small DDS subscriber overhead |
| Camera JPEG/mp4v results | Identical; separate optional upload | New Backend API required for cloud access |
| STREAM tailnet MJPEG | Identical; announcement journaled DEFERRED | Relay/FE integration remains PROPOSED |
| Capture success | Still capture success | Upload/processing states are separate |
| Agent cancellation/lifecycle | Identical | Gateway shutdown does not cancel Agent steps |
| Nav2/sensing/vision/audio | Identical | No hardware subscription or control added |
| Local media ownership/storage | Identical | Gateway UID/root mapping must match deployment |

Reason: add reliable integration infrastructure without changing handed-over
Phase 1 contracts. Backend adds authenticated idempotent ingestion, storage,
processing, authorization and media notifications. FE adds gallery/players/state
handling using Backend URLs. Existing raw result consumers can continue unchanged.

New dependencies are confined to Gateway: rclpy, std_msgs, YAML, launch/launch_ros,
ament_index_python, setuptools, pytest for tests. HTTPS, persistence and hashing
use Python's standard library. OpenSSL is used only to generate temporary test
certificates. OpenCV originally generated SYNTHETIC fixtures during development;
Gate C retains them only as source-encoded constants in test/media_fixtures.py,
decoded under pytest temporary directories. There are no image/video files in
the proposed commit. Gateway/tests do not import OpenCV or open physical cameras.

Runtime costs: one upload worker and at most one per-transfer watchdog thread,
bounded event DB, hashing/file I/O, and HTTPS bandwidth.
No production scheduling/resource settings were changed. Resource competition
must be evaluated in a later authorized deployment; mock tests cannot prove Nav2
timing or hardware regression safety.

Regression evidence: read-only inspection plus Git diff/status confirms frozen
files unchanged. Only Gateway tests/build are executed. Existing AgentNode tests
were deliberately not run: their fixture constructs other adapters even when
navigation is mocked. Previous hardware E2E passes remain user-supplied baseline,
not newly reproduced evidence.

No old contract exception, Phase 1 migration, motor command, production restart,
container runtime change, commit, push, or merge is part of this delivery.

## M4 additive compatibility impact

| Area | M4 behavior / impact |
|---|---|
| Defaults | upload_enabled=false, realtime_enabled=false, commands_enabled=false; no endpoint or credentials |
| Existing result subscription | Same topic/type/QoS; callback independently fans out to Media and optional Realtime |
| Phase 1 request publication | Only with explicit realtime+commands enablement, authenticated/resumed session and fresh authorized command |
| ROS contracts | Exact existing step/cancel request/result and current_zone JSON; no Agent source import or change |
| Media journal/uploader | Unchanged files, tables, statuses, idempotency and upload filtering; separate realtime.sqlite3 |
| Realtime recovery | No automatic robot command replay; possible publication becomes DELIVERY_UNCERTAIN |
| Shutdown / disconnect | Does not cancel or stop an Agent step |
| Dependencies | Optional pinned websockets 16.1.1 and jsonschema 4.25.1; full closure in requirements-realtime.txt |
| Deployment | Dependencies installed only in disposable /tmp test venv; production interpreter/image unchanged |
| Resources | One I/O thread, one journal thread, at most one DNS executor thread; bounded queues/message sizes; extra SQLite syncs and WSS bandwidth when enabled |

Realtime initialization failure is isolated from Media ingestion. Media's existing
durable callback and the new publication timer share the ROS executor; storage
latency can delay callbacks. Resource coexistence with Nav2/camera remains a later
authorized hardware/deployment check. Existing ROS publishers are trusted: no
SROS2/firewall change or cryptographic ROS source authentication is introduced.
The Backend contract is PROPOSED, not a change to Phase 1. Test evidence separates
105 M4 cases from the unchanged 143-test Media regression suite.

The new Gateway journal has a transactional migration for the initial uncommitted
schema: legacy STREAM rows move out of jobs; a source-path index supports safe
discovery. Original keys, file jobs and attempt counts are preserved. This does
not modify Robot Agent storage or business contracts.

## BE/FE handover preparation at a9f6f31

Documentation-only guides, JSON examples and a documentation schema clarify the
committed implementation and proposed BE/FE contracts. No Robot Agent/Gateway
runtime, tests, config, ROS interface, feature default, dependency or Docker file is
changed. Documentation schemas are not installed or used by Gateway runtime.
Original results remain unchanged; application projections belong to Backend.

## M5 compatibility

Only Gateway code/config/manifest, new tests/schema/examples and Phase 2 docs change.
No Robot Agent/Phase 1 source/tests or navigation/World Model data is modified.
The original M4 JSON Schema/examples, Media implementation/schema/statuses and all
248 baseline tests remain intact. M4 envelope, subprotocol, heartbeat, ACK/resume,
command identity and uncertainty behavior are preserved; M5 advertises one optional
capability and requires a separate explicit BE opt-in before sending new types.

M5 false defaults create no map/path/TF subscriptions or extra worker. When enabled,
the existing Gateway gains one worker, bounded TF buffer and read-only source
subscriptions; no second StepResult/current_zone subscriber, command publisher,
node or WSS connection. M5 snapshot ACK/SQLite state is separate from M4 outbox;
telemetry does not consume its durable sequences. M4 reliable work drains first.
Shared socket/CPU/storage can still cause bounded contention; production hardware
timing is not established by mocks.

Catalog proposal validation does not alter active World Model semantics. Export
retains existing map/zone/endpoint/group fields; staged changes have activation
BLOCKED. Frontend geometry/editor contracts are PROPOSED and version-aware;
restricted-zone display is not a navigation safety guarantee. Existing BE/FE
contracts require no migration for deployments leaving M5 disabled.

## Final Web App v1 handover at 5813f4e

Documentation-only refresh covers the integrated M0–M5 reading order, complete
frozen action/parameter catalog and independent request examples, current regression
and separately reported stress evidence, permanent provisioning gaps and navigation
policy limits. New catalog examples use the existing StepRequest shape and add no
runtime schema, topic, action field or service. LOG_EVENT/PUSH_ALERT remain
Backend-owned and robot NOTIFY remains fail-closed.

The exact pre-documentation tree was bd88573d61a58f51b5a6450aa5627cb7890780cf,
committed as merge 5813f4e (f0027a2 + 0115b28). Fresh integration evidence is
603 PASS/0 FAIL/1 existing SKIP; two packages build; Gateway 307 baseline retained.
Eight reported synthetic WSS stress scenarios are separate evidence, not physical
or production E2E. Historical milestone records are preserved.

Only docs/handovers/phase-2/ changes in this task. Agent/Gateway/Nav2/SLAM, maps,
World Model, package manifests, Docker configuration, feature defaults and the
unrelated untracked tructure" remain unchanged. Original realtime_journal.py EOF
whitespace warning is preserved. No source migration, map semantics correction,
active boundary/geofence, install, hardware operation, commit, push or PR is made.
