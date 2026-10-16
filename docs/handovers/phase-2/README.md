# Phase 2 handover — Media v1 and Realtime v1

Scope: committed M0–M3 Media v1 (`d64f8d5`) and M4 Realtime v1 (`a9f6f31`) on
`feat/robot-gateway-realtime`. Approved M5 work continues on
`feat/robot-gateway-map-zone`, baseline `2cc2835`; M6–M8 are DEFERRED. This directory supersedes the earlier
proposed `docs/phase2/` location.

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

## Committed Media v1 file inventory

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

M0–M4 are now committed; the user reports they were pushed. Historical Gate C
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
map/zone activation remains BLOCKED; actual runtime map/provider identity, real
Backend/FE dashboard and HARDWARE E2E remain unverified. Exact counts/build evidence
are in test-evidence.md. No commit/push/merge or M6 is part of this delivery.
