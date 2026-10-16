# BE/FE implementation handover — Web App v1, M0–M5

Source baseline: merge `5813f4e` on `integration/webapp-v1-robot`, parents
`f0027a2` and `0115b28`, tree `bd88573d61a58f51b5a6450aa5627cb7890780cf`.
Media v1 is `d64f8d5`, Realtime v1 `a9f6f31`, original handover `2cc2835`,
M5 `0115b28`. The fresh pre-commit integration regression verified this exact
tree: **603 PASS, 0 FAIL, 1 SKIP**, two ROS packages built. This documentation
update does not rerun hardware/production E2E or modify runtime source. Exactly
one robot is supported; real Backend/Frontend deployment remains unverified.

## Read in this order

| Reader | Implementation material |
|---|---|
| Everyone | This document: status, ownership, decisions and deployment gates |
| Workflow implementers | [Frozen action/parameter catalog](robot-action-catalog.md), [20 request examples](examples/robot-actions.json); use existing payloads, not new action fields |
| Backend realtime | [BE realtime guide](backend-realtime-integration.md), [wire contract](realtime-gateway-contract.md), [runtime schema](../../../ros2_ws/src/robot_gateway/robot_gateway/protocol/realtime-v1.schema.json) |
| Backend media | [BE media guide](backend-media-integration.md), [existing media contract](media-contract.md) |
| Backend maps/catalog | [M5 wire contract](map-zone-contract.md), [source/runtime design](map-telemetry-integration.md), [navigation limitations](navigation-map-limitations.md) |
| Frontend | [FE guide](frontend-integration.md), [map guide](frontend-map-integration.md), [application examples](examples/frontend.json) |
| QA / deployment | [Staged acceptance plan](integration-acceptance.md), [operations](deployment-and-recovery.md), [historical test evidence](test-evidence.md) |

## Contract authority and verified status

**CONFIRMED** means verified current robot/Gateway behavior, not Backend agreement.
**PROPOSED** means a BE/FE contract requiring team sign-off. A schema/example that
validates does not prove a server exists. No production hostname, credential,
Backend repository implementation or FE deployment has been verified.

| Area | CONFIRMED implementation | Evidence / remaining boundary |
|---|---|---|
| Phase 1 | Frozen step/cancel/zone String JSON interfaces; Agent executes existing actions | No Phase 1 change in this handover |
| Media | Successful CAPTURE_MEDIA SNAPSHOT/VIDEO queue, safe JPEG/MP4 access, HTTPS multipart, stable keys, retry/recovery | Unit/mock HTTPS tested; production API remains PROPOSED |
| Realtime | Outbound WSS, auth, heartbeat, rotation, durable event replay, intent journal, no command replay | Unit/mock WSS/isolated Fake Agent ROS tested; actual BE service remains PROPOSED |
| Results | Original SUCCEEDED/FAILED/CANCELED payloads, null/unmatched IDs, cancel receipts, latest zone | Delivery begins only after journal acceptance; missed ROS events cannot be reconstructed |
| STREAM | Existing tailnet-only MJPEG; Media announcement retained as DEFERRED; Realtime forwards original StepResult | No file upload, automatic relay, source-registration HTTP call or binary WSS tunnel |
| M5 | Bounded map snapshots/chunks, pose/localization/path/trail, catalog export and staging | Synthetic ROS/WSS and separately reported stress tested; no active map/catalog/geofence writes |
| Backend | No production service established by this repository | Must implement persistence, orchestration, media, FE projection and relay |
| Frontend | No application implementation established here | Proposed application API/schema in this kit |
| Verification | Fresh integration: 603 PASS/0 FAIL/1 SKIP; Gateway 307; two packages built; schema examples pass | Historical M4 248 and M5 307 records retained; eight separately reported stress scenarios are additional, not pytest or production E2E |

Current source anchors: Gateway `node.py`, `events.py`, `upload_client.py`,
`worker.py`, `store.py`, `media_paths.py`, `realtime_protocol.py`,
`realtime_session.py`, `realtime_store.py`, `realtime_transport.py`, `ros_bridge.py`,
configuration and protocol files under `ros2_ws/src/robot_gateway/`.
Mocks/fixtures: `test/mock_realtime_backend.py`, `test/test_https_integration.py`,
`test/realtime_helpers.py`, `test/conftest.py`, `test/media_fixtures.py`.
Mock indexes are in memory; they do not implement production Backend durability.

## Ownership matrix

Component responsibilities are explicit even if Backend deploys several of them
in one service. Robot Agent executes frozen steps; Robot Gateway transports and
journals existing ROS payloads. Backend Workflow Executor owns authorization,
sequencing/branching, persistent workflow state and LOG_EVENT/PUSH_ALERT. Backend
Realtime Gateway owns robot authentication, single-session fencing, heartbeat
leases, durable ACK/cursors and uncertainty reconciliation. Backend Media Service
owns authenticated ingestion, idempotent private storage, derivatives, secure
asset access and an approved live relay. Frontend Web App talks only to Backend,
renders delivery/execution/media/freshness separately and never operates ROS.

| Work / decision | Robot / Gateway | Backend | Frontend |
|---|---|---|---|
| Physical action, safety, capture, existing cancellations | Agent owns execution; frozen | Authorize/sequence requests | Request user intent through BE |
| Workflow Executor, business state, LOG_EVENT/PUSH_ALERT | Reject Backend-owned NOTIFY | Sole owner, durable | Display authorized state |
| WSS initiation, ROS bridge, local journals | Implemented | Implement server/session/ACK/resume | No robot connection |
| Credential identity, issuance/revocation | Read private scoped token; rotate file operationally | Provision/validate/expire/revoke | Never receives robot credentials |
| DELIVERY_UNCERTAIN | Persist, block replay/new dispatch; retain evidence | Reconcile and stop unsafe orchestration | Display explicit uncertainty; no blind retry |
| JPEG/MP4 transport | Implemented optional HTTPS upload | Implement ingestion/idempotency/private storage | Fetch authorized BE assets |
| Thumbnail/poster/transcoding | None | Implement bounded processing and states | Render readiness/failure/fallback |
| Robot presence | Heartbeat and local diagnostics | Session lease/offline projection | Display freshness and readiness separately |
| Zone | Coalesced existing payload | Persist latest + observation time | Show stale/unknown zone honestly |
| Map/pose/path/trail | M5 read-only source adapters and bounded latest-state transfer | Assemble/checksum/commit before M5 ACK; retain versions/history | Render correct coordinates, unknown cells and stale/unavailable states |
| Catalog edits | Export original World Model; stage validated proposals, activation BLOCKED | Own drafts, versions and future activation design | Version-aware editor; never present STAGED_NOT_ACTIVE as applied |
| Live camera | Existing tailnet MJPEG; no new source/relay | Choose reachability/ACL/relay/auth | Same-origin authorized player |
| Acceptance evidence | Maintain Gateway evidence | Server/persistence/security evidence | Browser/accessibility/playback evidence |
| Release configuration | Verify mounts, UID, supervision, dependencies | Endpoint/TLS/token/storage ownership | App auth/CSP/URL lifecycle |

## Deployment inputs and feature gates

The tracked `config/gateway.yaml` and `Config` defaults have all five flags false:
`upload_enabled`, `realtime_enabled`, `commands_enabled`, `map_telemetry_enabled`,
`catalog_sync_enabled`. Upload and WSS URLs and
credential paths are empty. Upload and realtime are independent. Commands require
realtime plus authenticated/resumed and armed session. Commands false still allows
result/zone delivery when realtime is enabled; dispatch/cancel are rejected.

| Configuration | Required deployment value / invariant |
|---|---|
| robot_id | Stable `hsmibot` installation identity, matching authenticated BE identity; do not change with existing journals |
| upload_url / realtime_url | BE-confirmed HTTPS / WSS URL, no query credentials/redirects; no URL supplied by this kit |
| token_file / realtime_token_file | Absolute owner-only regular single-link files, same UID, no symlink; distinct scoped tokens recommended |
| ca_file / realtime_ca_file | System trust if empty, otherwise approved CA file; no TLS verification bypass |
| producer_media_root | Exact path in existing StepResults, default `/home/ubuntu/ros2_ws/media` in Docker |
| media_root | Verified local view of that producer root; do not assume host/container paths equal |
| state_dir | Persistent owner-only directory, default `/home/ubuntu/share/robot_gateway/state`; preserve queue.sqlite3, realtime.sqlite3, optional maps.sqlite3 and locks |
| runtime | ROS Humble + Python 3.10 environment with rclpy/std_msgs/YAML and optional realtime closure |
| map identity/catalog | Explicit map_id, frame/topic/QoS binding and read-only map_catalog_file; packaged defaults are empty, not inferred from navigation launch |

Pinned WSS dependency is **websockets==16.1.1**; transport rejects a different
installed version. **jsonschema==4.25.1** is the schema dependency. Use the full
seven-package [requirements closure](../../../ros2_ws/src/robot_gateway/requirements-realtime.txt)
for future approved provisioning. Colcon does not install these extras. Earlier
tests used a disposable `/tmp` venv; its existence is not deployment provisioning.
No dependency installation is performed by this handover task. Source Humble and
use the approved interpreter consistently with the installed console scripts.

Prior inspection verified host repository `ros2_ws` -> container
`/home/ubuntu/ros2_ws`, and host `share` -> `/home/ubuntu/share`, UID 1000,
host network/IPC in `gfa26se22-hsmibot-ros`. Reverify at actual deployment and
confirm Agent process overrides. Keep journals/secrets/media outside tracked docs.
See [operations](deployment-and-recovery.md) for exact limits and recovery tooling.

Gate sequence: agree contracts -> isolated mocks -> real staging BE with synthetic
sources -> staging FE -> separately approved physical E2E -> production review.
Do not enable production commands merely because WSS is ONLINE. Establish initial
Agent idle state, sole request-topic writer and preservation of local dedup state.

## Decisions Backend must confirm

Record owner, decision, environment and sign-off date for every row. All are OPEN
unless the responsible team records agreement; commit/push of Gateway is not agreement.

| ID | Required decision | Blocking scope |
|---|---|---|
| D01 | Actual WSS URL/path, exact v1 schema/subprotocol and supported limits | Real BE realtime |
| D02 | Robot identity/token scopes, issuer, expiry, revocation and file-rotation operations | Authentication |
| D03 | TLS chain, staging/production trust, proxy Upgrade/idle timeouts and session fencing across BE instances | Deployment |
| D04 | Heartbeat interval/presence lease, clock sync and stale-zone policy | Presence / expiry |
| D05 | DB technology, durable event transaction, unique indexes, cursor/backup/retention ownership | ACK/resume |
| D06 | Execution-unique workflow/step IDs, serialized dispatch, expiry and application request dedup | Command safety |
| D07 | DELIVERY_UNCERTAIN escalation and operator evidence; missing local clearance capability | Continued execution after lost terminal result |
| D08 | HTTPS upload URL, accepted multipart/receipt, maximum body incl overhead, rate limits and Retry-After | Real uploads |
| D09 | Idempotency conflict/concurrent-upload policy, durable object/DB commit and replay retention | One original per capture |
| D10 | Private storage, retention/deletion, privacy, decoder sandbox, derivatives/codecs and processing SLA | Media availability |
| D11 | FE API/event names/schema, user authorization, session/CSRF, signed versus same-origin URLs | BE/FE implementation |
| D12 | MJPEG tailnet reachability/ACLs, source allowlist, viewer limits and frame-freshness policy | Live camera |
| D13 | Missing upload-state reporting, capacity alerts, journal archival, quotas/backups/log rotation | Operations |
| D14 | Staging evidence owners, hardware authorization and production release/rollback authority | Acceptance/release |
| D15 | Accept optional map_zone_v1, separate snapshot ACK/assembly/retention and staging-only version contract | M5 BE/FE integration |
| D16 | Bind saved raster, map_id/catalog hashes, map/odom/base frames and actual topic/QoS providers | Physical telemetry deployment |
| D17 | Resolve gray-205 semantics, prohibited external areas, final boundary/footprint margins and future enforcement design | Navigation safety; no activation in M0–M5 |
| D18 | Permanent image/venv/model provisioning, action-catalog review and operational limits beyond frozen validators | Reproducible deployment and workflow validation |

D07 is a concrete capability limit: current Gateway has no reconcile/reset message
or CLI to clear DELIVERY_UNCERTAIN. A genuine terminal StepResult can resolve the
local dispatch. A BE-only business decision or `allow_new_steps=true` cannot clear
the global unresolved-step guard. If evidence is irretrievably absent, keep
execution blocked and request a separately reviewed Gateway recovery extension.
Do not delete DBs, reuse IDs or invent a terminal result to work around it.

D13: WSS does not expose Media queue/attempt/failure status; its heartbeat contains
only `media_upload_enabled`. Absence of an asset means UNKNOWN/pending confirmation,
not proven upload failure. No HTTP status-query API exists on the robot.

## Example authority

[Robot action examples](examples/robot-actions.json) are source-derived payloads,
checked against unchanged stepRequest parsing/schema and source parameter validators.
They cover 11 robot action pairs; two NOTIFY examples are rejection cases only.
Do not treat CHECK_IF examples as proof a referenced live Agent context exists.

[WSS examples](examples/realtime.json) are complete envelopes checked against the
unchanged runtime schema and parser, including schema-only illustration cases.
[Media examples](examples/media.json) are derived from existing synthetic bytes and
checked against normalization/transport plus a documentation schema.
[FE examples](examples/frontend.json) and
[documentation schema](examples/integration.schema.json) are **PROPOSED**, unimplemented
application contracts. The doc schema adds no runtime enforcement or installed file.
Illustrative timestamps must be regenerated for live commands. Example sets are
independent cases, not an ordered replay script.
