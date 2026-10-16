# Open issues and deferred work

BE/FE implementation decisions D01–D18, blocking scope and ownership are tracked in
[integration-handover.md](integration-handover.md). Existing issues below remain
open until their owners record actual agreement/evidence. Committed Gateway code
does not confirm production Backend endpoints or completed FE integration.

| Status | Issue / next owner |
|---|---|
| BLOCKED | Production upload: Backend must confirm endpoint, proposed receipt/idempotency semantics, authentication provisioning, limits and retention. Mock development is complete independently. |
| BLOCKED | Production STREAM: Backend tailnet reachability and actual browser/session integration are unavailable. Confirm before selecting direct relay or outbound transport. |
| PROPOSED | Validate actual running Agent media/stream process overrides before enabling a production Gateway. Default-path bind persistence is verified; shell-specific overrides are not. |
| PROPOSED | Confirm deployed Gateway supervision, log rotation, quotas and bandwidth/resource budget. No production settings changed. |
| PROPOSED | Agree queue/idempotency retention and operator procedure before 10,000 tombstones/candidates or state high-water mark. No automatic eviction/deletion. |
| PROPOSED | Missing downtime events require genuine persisted evidence for association; local discovery cannot reconstruct original workflow metadata. Stronger durable event delivery requires approved integration work. |
| PROPOSED | DDS publishers are within the trusted ROS boundary. Deployment must restrict access to the ROS network/domain; application parsing does not authenticate ROS publishers. No firewall/SROS2 configuration was changed in this milestone. |
| PROPOSED | Durable callback journaling can wait for SQLite locks (one-second busy timeout) and disk sync. File/network upload runs outside the ingestion lock; hard realtime callback latency is not promised. |
| DEFERRED | Hardware regression, live upload and actual Backend/FE browser E2E require credentials, confirmed contracts, deployment review and explicit hardware approval. |
| DEFERRED | Media decoder validation/thumbnail/transcoding and private storage belong to Backend. Robot-side signature checks are not full media validation. |
| IMPLEMENTED / MOCK INTEGRATION TESTED / ROS INTEGRATION TESTED | M4 WSS client, durable delivery journal, requests/results/cancellation/current-zone transport. See realtime-gateway-contract.md and test-evidence.md. |
| BLOCKED for production | Backend must agree the PROPOSED hsmibot.gateway.v1 schema and implement WSS authentication/session ownership, durable ACK/cursor, deduplication and DELIVERY_UNCERTAIN reconciliation. No actual endpoint/token supplied. |
| PROPOSED | Deployment must provision pinned optional Python dependencies; only a disposable /tmp test venv was changed. Establish initial Agent idle state and sole request-topic ownership before commands_enabled=true. |
| PROPOSED | Realtime inbox/execution tombstones need reviewed archival before capacity. Explicit ACK-prefix pruning exists; no unsafe automatic command tombstone eviction or uncertainty reset. |
| KNOWN LIMITATION | Frozen volatile ROS topics have no producer ACK or durable replay. Results missed before journal acceptance cannot be recovered; full disk disarms commands but can lose new evidence. |
| KNOWN LIMITATION | Agent acceptance/readiness is UNKNOWN; ROS publish success does not prove execution. Link loss does not stop an active step. A successful cancel receipt is not terminal step evidence. |
| KNOWN LIMITATION | No reconcile/reset API clears a locally uncertain dispatch. Without genuine terminal evidence, continued command execution is blocked pending separately reviewed recovery capability (D07). |
| KNOWN LIMITATION | Media upload queue/status/failure is not forwarded over WSS. BE/FE cannot infer robot upload progress from heartbeat or asset absence (D13). |
| DEFERRED | Hardware/production Backend validation of M4, resource coexistence, actual power-loss and deployment supervision require separate approval. |
| IMPLEMENTED / MOCK INTEGRATION TESTED / ROS INTEGRATION TESTED | M5 map snapshots, fresh pose/localization, planned path, bounded actual trail and read-only catalog export/staging; see map-zone-contract.md. |
| BLOCKED for deployment | Confirm active production /map provider, /plan publication/QoS and map/odom/base frames. Initial graph inspection lacked live sources; the later isolated saved-map Map Server PASS does not prove physical telemetry availability. |
| BLOCKED for deployment | Bind configured map_id to actual raster. Navigation launch default map_01 differs from World Model map_classroom_2; frame equality alone cannot prove semantic identity. |
| PROPOSED | BE must accept optional map_zone_v1 after M4 resume, implement separate durable snapshot ACK/assembly, private long-term map/catalog storage and version-aware FE projections. No BE/FE implementation is claimed. |
| BLOCKED | Active map/zone/endpoint activation, navigation restriction updates, localization reset and active World Model writes require separate design/approval. STAGED_NOT_ACTIVE is never applied. |
| PROPOSED | M5 proposal archival beyond 128 decisions, full snapshot pacing, map cell limits, CPU/RSS measurements, clock/freshness policy and BE incomplete-chunk retention require operational agreement. |
| DEFERRED | M6 mapping sessions, M7 enrollment/recognition synchronization, M8 natural voice. No work on these milestones is included. |
| BLOCKED for navigation activation | Gray-205 semantics unresolved; operator visually accepted draft boundary and prohibited T1–T4, but no geofence/map change is deployed. Illustrative inset is not physical clearance certification; see navigation-map-limitations.md. |
| FUTURE BRANCH | Autonomous zone coverage and realtime collision-avoidance enhancements, map-policy correction and approved operational-boundary enforcement require separate design, simulation, hardware approval and acceptance. |
| PROPOSED | Complete permanent image/venv, Agent manifest dependency and vision model/gallery provisioning; current /tmp development environment is not a production deployment artifact. See deployment-and-recovery.md. |
| IMPLEMENTED / REGRESSION VERIFIED | Exact integration tree committed as 5813f4e: 603 PASS/0 FAIL/1 SKIP, two package builds PASS; separate reported M5 stress eight PASS. These do not close real BE/FE or physical safety gates. |

Exactly one robot is supported. Existing WonderEcho preset behavior is unchanged;
dynamic TTS synthesis is not proof of physical audio playback. No recognition
thresholds, biometric synchronization, motor controls, map activation, or new
world-model behavior are introduced.
