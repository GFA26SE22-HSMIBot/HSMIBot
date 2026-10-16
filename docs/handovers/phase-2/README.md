# Web App v1 Robot integration handover — M0–M5

Verified integration baseline: `5813f4e` on `integration/webapp-v1-robot`, parents
`f0027a2` (main) and `0115b28` (finalized Robot Agent and Gateway M0–M5), source
tree `bd88573d61a58f51b5a6450aa5627cb7890780cf`. Agent remains byte-identical to
`ae06747`. No production activation or Backend/Frontend certification is implied.
M6–M8 remain DEFERRED. This directory supersedes the proposed `docs/phase2/` path.

Fresh regression of the exact tree later committed as `5813f4e`: **603 PASS,
0 FAIL, 1 SKIP**, including **307 Gateway tests = 143 Media + 105 M4 + 59 M5**;
Robot Agent 270 PASS/1 SKIP, Vision 26 PASS, both ROS packages built. Tests used
domain 199, localhost and fakes/synthetic sources; no physical hardware operated.
Separate operator-reported full-size M5 stress: eight scenarios PASS, not included
in 603. Evidence provenance and historical records are in [test evidence](test-evidence.md).

## Reading order

1. [Integration handover](integration-handover.md): ownership, confirmed/proposed status and open BE decisions.
2. [Frozen action/parameter catalog](robot-action-catalog.md) and [request examples](examples/robot-actions.json): existing Agent payloads, outputs, failures and cancellation limits.
3. [Backend realtime guide](backend-realtime-integration.md) and [WSS wire contract](realtime-gateway-contract.md): M4 auth/session, ACK/resume and command uncertainty.
4. [Backend media guide](backend-media-integration.md) and [media contract](media-contract.md): M0–M3 upload, idempotency, storage and relay responsibilities.
5. [M5 map/zone contract](map-zone-contract.md), [telemetry/deployment](map-telemetry-integration.md) and [navigation/map limitations](navigation-map-limitations.md): snapshots, pose/path/trail, staging and unimplemented safety enforcement.
6. [Frontend guide](frontend-integration.md), [map guide](frontend-map-integration.md) and [FE examples](examples/frontend.json): Backend-authorized projections and rendering.
7. [Deployment/recovery](deployment-and-recovery.md), [acceptance gates](integration-acceptance.md), [test evidence](test-evidence.md), [compatibility](compatibility-impact.md) and [open issues](open-issues.md).

Robot capabilities are implemented; BE/FE service responsibilities and integration
contracts remain PROPOSED until independently accepted and tested. All five Gateway
feature flags ship false; URLs/credentials are not provided. LOG_EVENT/PUSH_ALERT
belong to Backend; robot NOTIFY remains fail-closed. A connected dashboard is not
navigation authorization. The visually accepted draft boundary is not deployed.

Status vocabulary: PROPOSED, IMPLEMENTED, UNIT TESTED, MOCK INTEGRATION TESTED,
ROS INTEGRATION TESTED, HARDWARE E2E PASS, BLOCKED, DEFERRED.
Implementation does not establish hardware
or production Backend/browser E2E success.

## Changes Since Phase 1

- NEW independent `robot_gateway` ament Python package.
- Durable capture-event journal, bounded single-worker media uploader, stable
  idempotency, explicit retry/failure/reconciliation states, and queue CLI.
- STREAM announcements are journaled as DEFERRED; the MJPEG server is unchanged.
- No Phase 1 source, tests, topics, request/result fields, or lifecycle changes.
- Upload is disabled in the shipped example. No production URL or token exists.
- M4 adds outbound authenticated WSS, a separate durable command/event journal,
  executor-owned ROS publication, heartbeat, resume and uncertainty reporting.
- Realtime and command publication are independently disabled by default. The
  existing result subscriber feeds Media and Realtime independently.

**BE/FE developers: start with the [implementation handover kit](integration-handover.md).**
It links dedicated Backend realtime/media guides, Frontend requirements, complete
validated JSON examples, deployment inputs, ownership/decision tables and a staged
E2E acceptance plan. BE-facing and FE-facing APIs remain PROPOSED until team agreement.

For implementation background read [architecture](architecture.md), then [media contract](media-contract.md),
[Backend/Frontend integration](backend-frontend-integration.md),
[operations](deployment-and-recovery.md), [test evidence](test-evidence.md),
[compatibility](compatibility-impact.md), and [open issues](open-issues.md).
The complete **PROPOSED** Backend WSS contract is in
[realtime-gateway-contract](realtime-gateway-contract.md), with linked versioned
JSON Schema and validated examples. No production Backend endpoint is implemented
or confirmed by this repository.

Media development uses synthetic fixtures and a mock HTTPS Backend. Backend and
Frontend changes described here are PROPOSED and owned by those teams, not
implemented in their separate repositories.

M0 inspection is complete. M1–M3 and M4 are IMPLEMENTED, UNIT TESTED, MOCK INTEGRATION
TESTED, and ROS INTEGRATION TESTED. Exact Gate C commands/counts are in test evidence;
the committed Media baseline was 143 tests. M4 evidence is recorded separately
from historical Media evidence.
Production Backend/FE integration is BLOCKED pending confirmed contracts and
reachability; hardware E2E is DEFERRED. See test evidence for precise boundaries.

## Historical Media v1 file inventory

| Paths under ros2_ws/src/robot_gateway | Purpose |
|---|---|
| package.xml, setup.py, setup.cfg, resource/robot_gateway | ament packaging and entry points |
| config/gateway.yaml, launch/gateway.launch.py | safe disabled-upload defaults and independent launch |
| robot_gateway/__init__.py, config.py, events.py | package, configuration and input normalization |
| robot_gateway/media_paths.py, store.py | secure media descriptors and SQLite journal |
| robot_gateway/upload_client.py, worker.py | bounded HTTPS transport and retry/recovery worker |
| robot_gateway/service.py, node.py, cli.py | ingestion, ROS lifecycle, reconciliation/status CLI |
| test/conftest.py | synthetic setup and injected transport |
| test/test_events_config.py, test_media_paths.py, test_store_worker.py | unit, filesystem and persistence coverage |
| test/test_https_integration.py, test_ros_ingestion.py | loopback TLS and isolated ROS coverage |
| test/test_gate_c_audit.py | concurrency, migration, callback and validation regressions |
| test/media_fixtures.py | source-encoded synthetic test data, decoded only into temporary directories |

Nine documents in the Media v1 baseline: README, architecture, media-contract,
backend-frontend-integration, deployment-and-recovery, compatibility-impact,
implementation-log, test-evidence and open-issues. Baseline total: 33 files.

## M4 additions

| Paths under ros2_ws/src/robot_gateway | Purpose |
|---|---|
| requirements-realtime.txt | Python 3.10-compatible pinned optional dependency closure |
| robot_gateway/realtime_protocol.py, protocol/*.json | strict parsing, versioned schema and complete examples |
| robot_gateway/realtime_store.py, realtime_journal.py | independent SQLite inbox/outbox and bounded persistence worker |
| robot_gateway/realtime_transport.py, realtime_session.py | TLS/authentication, lifecycle, heartbeat, ACK and resume |
| robot_gateway/ros_bridge.py | existing-node integration, durable intent, command publication and zone coalescing |
| test/realtime_helpers.py, mock_realtime_backend.py | temporary test state and loopback TLS Backend |
| test/test_realtime_{protocol,store,session,wss,ros}.py | focused unit, mock WSS and Fake Agent ROS tests |

Existing config.py, config/gateway.yaml, node.py, cli.py and setup.py receive
additive changes. Existing Media implementation/tests/schema remain intact.
M4 added the tenth handover document, realtime-gateway-contract.md. The BE/FE kit
adds the dedicated guides and example/schema directory linked above.

Historical M0–M4 handover context (retained): those milestones were committed and
the user reported they were pushed. Historical Gate C
records below retain their original evidence/context. This handover-preparation
task changes Phase 2 documentation only and stops for review, with no commit,
push, merge, dependency installation, deployment, service restart or hardware action.
That documentation-only kit introduced no Backend/Frontend service or M5 runtime;
the subsequent separately approved M5 implementation is described below.

## M5 — map telemetry and non-invasive catalog staging

Gateway M5 implementation is additive and disabled by default. Start with
[map/zone contract](map-zone-contract.md), [verified sources and runtime design](map-telemetry-integration.md),
and [Frontend map guide](frontend-map-integration.md). Separate versioned schema
and complete examples are packaged under robot_gateway/protocol/map-zone-v1.*.json;
the original M4 schema remains unchanged. Features require explicit BE opt-in on
the existing session. Media/M4 journals and command contracts retain their behavior.

Map/TF/path conversion, bounded snapshot chunks, trail and read-only catalog
export/staging are IMPLEMENTED and tested with mock/synthetic sources. Active
map/zone activation remains BLOCKED; actual production map/provider identity, real
Backend/FE dashboard and HARDWARE E2E remain unverified. Exact counts/build evidence
are in test-evidence.md. These milestones are now included in `5813f4e`; this
final handover update changes documentation only, with no commit/push or M6 work.
