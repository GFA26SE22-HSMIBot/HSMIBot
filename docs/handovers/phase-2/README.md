# Phase 2 handover — Robot Gateway Media v1

Scope: M0–M3 on `feat/robot-gateway-media`. M4–M8 are DEFERRED and require
separate approval and branch confirmation. This directory supersedes the earlier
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

Start with [architecture](architecture.md), then [media contract](media-contract.md),
[Backend/Frontend integration](backend-frontend-integration.md),
[operations](deployment-and-recovery.md), [test evidence](test-evidence.md),
[compatibility](compatibility-impact.md), and [open issues](open-issues.md).

Media development uses synthetic fixtures and a mock HTTPS Backend. Backend and
Frontend changes described here are PROPOSED and owned by those teams, not
implemented in their separate repositories.

M0 inspection is complete. M1–M3 are IMPLEMENTED, UNIT TESTED, MOCK INTEGRATION
TESTED, and ROS INTEGRATION TESTED. Exact Gate C commands/counts are in test evidence;
the final audit run passed 143 tests with no failures, errors or skips.
Production Backend/FE integration is BLOCKED pending confirmed contracts and
reachability; hardware E2E is DEFERRED. See test evidence for precise boundaries.

## New file inventory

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

Nine new documents in this directory: README, architecture, media-contract,
backend-frontend-integration, deployment-and-recovery, compatibility-impact,
implementation-log, test-evidence and open-issues. Total new files: 33.

No commits, pushes, merges, production deployment, hardware tests, or runtime
configuration changes are authorized by this delivery. Gate C requires review
before committing or starting another phase.
