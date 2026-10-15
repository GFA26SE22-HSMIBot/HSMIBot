# Test evidence — Media v1 and Realtime v1

Historical Media v1 evidence: 2026-10-16 (Asia/Ho_Chi_Minh). Baseline revision ae06747 on
feat/robot-gateway-media. New Gateway changes are uncommitted.

That baseline was subsequently committed as `d64f8d5`. The separate M4 evidence
at the end of this document describes the current realtime branch and changes.

## Initial implementation results (before Gate C)

| Check | Actual result | Status |
|---|---|---|
| M0 root/branch/clean baseline | Expected repository and branch; initially clean | VERIFIED |
| Runtime mount/UID inspection | Workspace/share binds, host network/IPC, UID 1000 verified | VERIFIED |
| First pytest run | 99 passed, 1 intentional isolation skip, 10.87 s | UNIT TESTED / MOCK INTEGRATION TESTED |
| First isolated package test | 104 passed, 0 skipped, 11.07 s | ROS INTEGRATION TESTED |
| Final package build | 1 package finished, exit 0, 1.41 s | IMPLEMENTED / build verified |
| Pre-audit isolated package test | 106 passed, 0 failed, 0 skipped, 11.36 s | UNIT TESTED / MOCK INTEGRATION TESTED / ROS INTEGRATION TESTED |
| Pre-audit colcon test-result | 106 tests, 0 errors, 0 failures, 0 skipped | MOCK INTEGRATION TESTED / ROS INTEGRATION TESTED |
| Installed executable discovery | robot_gateway_node and robot_gateway_queue present | VERIFIED |
| Installed CLI --help | Exit 0; discover/event-file/retry-key flags present | VERIFIED |
| New Python AST and text whitespace | Passed; 18 Python files parsed | VERIFIED |
| Tracked Git diff and whitespace | Empty tracked diff; no Phase 1 modification | VERIFIED |
| Production Backend / browser E2E | Not run; contracts/reachability unavailable | BLOCKED |
| Camera/Nav2/motor/GPIO/I2C hardware tests | Not run | DEFERRED |

Build warnings: byte-compiling disabled because PYTHONDONTWRITEBYTECODE=1 was
deliberately set. These were warnings, not build/test failures. Historical Agent
pytest report (228 tests, zero failures/errors, one skip, October 13) was inspected
only; no existing Agent tests were executed or claimed as a new regression run.

## Previous implementation commands (before Gate C)

Commands executed from the host via narrowly approved Docker exec. All build,
install, test XML and ROS logs go to container `/tmp`, not existing workspace
build/install/log directories. No production process or container was restarted.

```bash
docker exec -e PYTHONDONTWRITEBYTECODE=1 gfa26se22-hsmibot-ros bash -c 'source /opt/ros/humble/setup.bash && colcon --log-base /tmp/robot-gateway-phase2/log build --base-paths /home/ubuntu/ros2_ws/src/robot_gateway --packages-select robot_gateway --build-base /tmp/robot-gateway-phase2/build --install-base /tmp/robot-gateway-phase2/install --event-handlers console_cohesion+'

docker exec -e PYTHONDONTWRITEBYTECODE=1 -e ROS_DOMAIN_ID=199 -e ROS_LOCALHOST_ONLY=1 -e ROBOT_GATEWAY_ISOLATED_TEST=1 -e ROS_LOG_DIR=/tmp/robot-gateway-phase2/ros-log gfa26se22-hsmibot-ros bash -c 'source /opt/ros/humble/setup.bash && source /tmp/robot-gateway-phase2/install/setup.bash && colcon --log-base /tmp/robot-gateway-phase2/log test --base-paths /home/ubuntu/ros2_ws/src/robot_gateway --packages-select robot_gateway --build-base /tmp/robot-gateway-phase2/build --install-base /tmp/robot-gateway-phase2/install --event-handlers console_direct+ --return-code-on-test-failure --pytest-args -q -p no:cacheprovider'

docker exec -e PYTHONDONTWRITEBYTECODE=1 gfa26se22-hsmibot-ros bash -c 'source /opt/ros/humble/setup.bash && source /tmp/robot-gateway-phase2/install/setup.bash && colcon test-result --test-result-base /tmp/robot-gateway-phase2/build --verbose && ros2 pkg executables robot_gateway && ros2 run robot_gateway robot_gateway_queue --help'

git --no-optional-locks status --short
git diff --name-only
git diff --check
```

Final XML: `/tmp/robot-gateway-phase2/build/robot_gateway/pytest.xml` INSIDE Docker.
Build/test logs: `/tmp/robot-gateway-phase2/log`. Temporary artifacts are not a
permanent evidence archive; this record captures commands and observed results.

Initial pytest command before enabling the guarded ROS test:

```bash
docker exec -e PYTHONDONTWRITEBYTECODE=1 gfa26se22-hsmibot-ros bash -c 'source /opt/ros/humble/setup.bash && cd /home/ubuntu/ros2_ws/src/robot_gateway && PYTHONPATH="$PWD" python3 -m pytest -q -p no:cacheprovider test --junitxml=/tmp/robot-gateway-first.xml'
```

## Coverage and evidence limits

Pure tests cover malformed/oversized JSON, unknown actions, unsuccessful results,
missing identifiers, invalid metadata, stream URL validation, immutable input,
configuration failures, deduplication and sanitized logging.

Filesystem/persistence tests cover valid checksum, invalid roots/traversal,
file/parent symlinks, hardlinks, empty/missing/oversized/signature/size failures,
pinned descriptors under replacement, in-place change detection, SQLite reopen,
claim recovery, attempt exhaustion, queue/disk limits, owner-only state, symlink
database rejection, discovery without inferred metadata, genuine event resolution
at capacity, operator replay without budget reset, and single-worker locking.

Injectable mock transport tests cover file modes, permanent errors, bounded and
successful retries, pinned checksum conflicts, and restart after Backend commit.

Loopback HTTPS tests use ephemeral self-signed localhost certificates explicitly
trusted only by test configuration. The mock verifies authentication, multipart
metadata/binary SHA-256 and size, no local file_path leakage, idempotent replay,
JPEG/MP4 delivery, 400/401/403/409/413/415/422/408/429/500/503/302 handling,
Retry-After, bad receipts, I/O and total timeouts, and failed trust verification.
A dropped response after mock asset acceptance produces two requests and one
asset. The mock asset index is in memory: this verifies gateway retries and
idempotency, not Backend crash durability. Fake bearer constants appear in test
source; generated token/certificate/key files remain in temporary directories.
No real credential is used.

ROS test explicitly requires domain 199, ROS_LOCALHOST_ONLY=1 and an opt-in guard.
It instantiates only Gateway and a synthetic String result publisher, verifies
exactly one matched subscription, journals a result, and shuts down both nodes.
No AgentNode, image subscription, camera stream, step request, navigation, motor,
GPIO or I2C operation is used. Default test mode skips this test unless isolated.

Fixtures are synthetic 32x32 pixels; MP4 is ten frames at ten fps. Gate C removed
the binary source files: test/media_fixtures.py now contains their encoded data,
and files are decoded only into pytest temporary directories. No personal media
was used. Checksums of the generated bytes remain:

| Fixture | Bytes | SHA-256 |
|---|---:|---|
| sample.jpg | 647 | f9dc49bbe7b9827b9da334080ef5284c92ab5bdcf126ef2ce2da9eb8e7bebd6b |
| sample.mp4 | 1022 | c1f57beb3d3033deb71c881714665b3c1d9e5751179ecd2ae4775f6ac94d619c |

These tests do not demonstrate real Backend durability, browser playback, tailnet
relay access, packet loss under production load, hard power-loss recovery,
real-time navigation coexistence, or hardware E2E. No HARDWARE E2E PASS status is
assigned to Phase 2.

## Gate C final review evidence

Final status: IMPLEMENTED, UNIT TESTED, MOCK INTEGRATION TESTED and ROS INTEGRATION
TESTED. No production Backend/browser or HARDWARE E2E PASS is claimed.

| Check | Actual result |
|---|---|
| Defect reproduction selection | 9 failed, 2 passed, 24 deselected (before fixes) |
| Affected parser/queue/audit tests | 92 passed, zero failures, 1.28 s |
| Complete pre-build source suite | 142 passed, 1 intentional ROS isolation skip, 14.25 s |
| Fresh audited package build | 1 package finished, exit 0, 1.43 s |
| Final isolated package suite | 143 passed, zero failed/skipped, 14.24 s |
| Final colcon test-result | 143 tests, 0 errors, 0 failures, 0 skipped |
| Installed defaults | upload_enabled=false; upload_url and token_file empty |
| Installed executables/CLI | Both executables discovered; queue --help exit 0 |
| Source/commit candidate audit | 33 UTF-8 text files, 20 Python files; AST/XML/whitespace checks pass |
| Git and artifact audit | No tracked changes, unexpected files, binary media, runtime DB, cache/build output, nested Git or common credential signatures |

Final test-module counts:

| Module | Passed |
|---|---:|
| test_events_config | 41 |
| test_gate_c_audit | 30 |
| test_https_integration | 28 |
| test_media_paths | 19 |
| test_ros_ingestion | 1 |
| test_store_worker | 24 |
| Total | 143 |

The nine reproduced failures are fixed by validation and transaction changes.
Additional coverage verifies migration of the initial Gateway journal, atomic
checksum pins/rollback, symlink-parent state creation rejection, enabled STREAM
exclusion, default no-network behavior, ingestion during blocked network I/O,
FIFO/permission rejection, controlled deep/oversized receipts and Connection:
close/chunked success. No Phase 1 import or modification was needed.

Exact final build and isolated test commands:

```bash
docker exec -e PYTHONDONTWRITEBYTECODE=1 gfa26se22-hsmibot-ros bash -c 'source /opt/ros/humble/setup.bash && colcon --log-base /tmp/robot-gateway-gate-c/log build --base-paths /home/ubuntu/ros2_ws/src/robot_gateway --packages-select robot_gateway --build-base /tmp/robot-gateway-gate-c/build --install-base /tmp/robot-gateway-gate-c/install --event-handlers console_cohesion+'

docker exec -e PYTHONDONTWRITEBYTECODE=1 -e ROS_DOMAIN_ID=199 -e ROS_LOCALHOST_ONLY=1 -e ROBOT_GATEWAY_ISOLATED_TEST=1 -e ROS_LOG_DIR=/tmp/robot-gateway-gate-c/ros-log gfa26se22-hsmibot-ros bash -c 'source /opt/ros/humble/setup.bash && source /tmp/robot-gateway-gate-c/install/setup.bash && colcon --log-base /tmp/robot-gateway-gate-c/log test --base-paths /home/ubuntu/ros2_ws/src/robot_gateway --packages-select robot_gateway --build-base /tmp/robot-gateway-gate-c/build --install-base /tmp/robot-gateway-gate-c/install --event-handlers console_direct+ --return-code-on-test-failure --pytest-args -q -p no:cacheprovider'

docker exec -e PYTHONDONTWRITEBYTECODE=1 gfa26se22-hsmibot-ros bash -c 'source /opt/ros/humble/setup.bash && source /tmp/robot-gateway-gate-c/install/setup.bash && colcon test-result --test-result-base /tmp/robot-gateway-gate-c/build --verbose && ros2 pkg executables robot_gateway && ros2 run robot_gateway robot_gateway_queue --help'

git --no-optional-locks status --short --untracked-files=all
git diff --exit-code HEAD
git diff --check
```

XML: `/tmp/robot-gateway-gate-c/build/robot_gateway/pytest.xml` inside Docker.
Artifacts were kept outside the production workspace build/install/log trees.
Only byte-compilation-disabled warnings appeared during build. The artifact audit
checked every candidate path/content for binary data, runtime/cache extensions,
unexpected files and common private-key/token patterns, supplemented by source
review; no real credentials were found. Git remains uncommitted on
feat/robot-gateway-media, with only the 24 Gateway and nine handover text files.

## M4 Gate C — final implementation evidence

Date: 2026-10-16, Asia/Ho_Chi_Minh. Branch `feat/robot-gateway-realtime`, baseline
`d64f8d5`. IMPLEMENTED / UNIT TESTED / MOCK INTEGRATION TESTED / ROS INTEGRATION
TESTED. **READY TO REVIEW**; no production deployment, real Backend/browser or
HARDWARE E2E PASS is claimed. Backend WSS endpoint/protocol remains PROPOSED.

| Final check | Observed result |
|---|---|
| Full rebuilt package suite | **248 passed**, 0 failed/errors/skipped, 24.35 s |
| colcon test-result | **248 tests, 0 errors, 0 failures, 0 skipped** |
| Media v1 regression | **143 passed**, all six original modules unchanged |
| New M4 coverage | **105 passed** across five modules |
| Final package build | **1 package finished**, exit 0, 1.52 s |
| Installed schema/examples | Included in site-packages; all complete examples validate |
| Installed config and Config defaults | realtime_enabled=false, commands_enabled=false, upload_enabled=false; URLs/token paths empty |
| Installed discovery/CLI | Both existing executables found; --help exit 0, two additive realtime flags |
| Dependency isolation | Pinned closure only in /tmp venv; global production Python 3.10.12 still has no websockets |
| Source boundary | No diff to robot_agent or Phase 1; no existing Media test or implementation module changed except additive node/config/CLI/packaging wiring |
| Commit hygiene | Candidate UTF-8 text only; no media, DB, caches, build output or real credentials; nothing staged |
| Unrelated file | Root `tructure"` unchanged; SHA-256 matches implementation-log.md; excluded from M4 scope |

The only build warnings were deliberately disabled byte-compilation due to
PYTHONDONTWRITEBYTECODE=1. No production process, container, image, Python
environment or runtime setting was restarted/reconfigured. Tests instantiate
Gateway and Fake Agent only, never import or start Robot Agent or operate devices.

| Module | Passed | Evidence |
|---|---:|---|
| test_events_config | 41 | existing Media unit |
| test_gate_c_audit | 30 | existing Media regression |
| test_https_integration | 28 | existing loopback HTTPS |
| test_media_paths | 19 | existing Media filesystem |
| test_ros_ingestion | 1 | existing isolated ROS ingestion |
| test_store_worker | 24 | existing Media persistence/worker |
| test_realtime_protocol | 48 | schema, bounds, Unicode, deadlines, disabled defaults |
| test_realtime_store | 23 | durability, transactions, business dedup, recovery, maintenance lock |
| test_realtime_session | 9 | lifecycle, bounded worker, error isolation, shutdown and backoff |
| test_realtime_wss | 20 | actual loopback TLS mock sessions |
| test_realtime_ros | 5 | actual isolated ROS + WSS + Fake Agent |
| Total | **248** | **143 Media + 105 M4** |

Intermediate results: source suite 237 passed before final boundary cases; first
rebuilt suite 243 passed. Final review added four trailing-newline identifier
cases and one maintenance-lock regression, producing the final 248. An early
collection attempt lost sourced ROS PYTHONPATH and failed importing std_msgs;
preserving it corrected the test invocation. No unresolved test failure remains.

### Exact final build and test commands

Executed inside the already running ROS container via narrow approved Docker exec:

```bash
docker exec -e PYTHONDONTWRITEBYTECODE=1 gfa26se22-hsmibot-ros bash -c 'source /opt/ros/humble/setup.bash && /tmp/robot-gateway-m4-venv/bin/python /usr/bin/colcon --log-base /tmp/robot-gateway-m4-build/log build --base-paths /home/ubuntu/ros2_ws/src/robot_gateway --packages-select robot_gateway --build-base /tmp/robot-gateway-m4-build/build --install-base /tmp/robot-gateway-m4-build/install --event-handlers console_cohesion+'

docker exec -e PYTHONDONTWRITEBYTECODE=1 -e ROS_DOMAIN_ID=199 -e ROS_LOCALHOST_ONLY=1 -e ROBOT_GATEWAY_ISOLATED_TEST=1 -e ROS_LOG_DIR=/tmp/robot-gateway-m4-build/ros-log gfa26se22-hsmibot-ros bash -c 'source /opt/ros/humble/setup.bash && source /tmp/robot-gateway-m4-build/install/setup.bash && /tmp/robot-gateway-m4-venv/bin/python /usr/bin/colcon --log-base /tmp/robot-gateway-m4-build/log test --base-paths /home/ubuntu/ros2_ws/src/robot_gateway --packages-select robot_gateway --build-base /tmp/robot-gateway-m4-build/build --install-base /tmp/robot-gateway-m4-build/install --event-handlers console_direct+ --return-code-on-test-failure --pytest-args -q -p no:cacheprovider'

docker exec -e PYTHONDONTWRITEBYTECODE=1 gfa26se22-hsmibot-ros bash -c 'source /opt/ros/humble/setup.bash && source /tmp/robot-gateway-m4-build/install/setup.bash && /tmp/robot-gateway-m4-venv/bin/python /usr/bin/colcon test-result --test-result-base /tmp/robot-gateway-m4-build/build --verbose && ros2 pkg executables robot_gateway && /tmp/robot-gateway-m4-venv/bin/python /tmp/robot-gateway-m4-build/install/robot_gateway/lib/robot_gateway/robot_gateway_queue --help'

git --no-optional-locks status --short --untracked-files=all
git diff --stat
git diff --check
git diff HEAD -- ros2_ws/src/robot_agent/
```

Final XML: `/tmp/robot-gateway-m4-build/build/robot_gateway/pytest.xml` inside Docker.
Logs: `/tmp/robot-gateway-m4-build/log`. These are disposable development artifacts,
not repository files or a permanent evidence archive. Additional read-only Python
checks verified installed Config/YAML defaults, packaged schema/examples, optional
dependency versions and XML module counts. AST/JSON/whitespace and Git-scope audits
passed; the unrelated file hash was rechecked without printing its contents again.

### Reliability and security evidence

Store tests cover crash recovery at RECEIVED, PUBLISH_INTENT and PUBLISHED;
no recovery path queues publication. Received-only becomes NOT_PUBLISHED;
possibly published becomes DELIVERY_UNCERTAIN. Same ID duplicates return the
stored decision, changed content is ID_CONFLICT, and fresh IDs cannot reuse an
attempted business execution. Atomic trigger failure rolls intent back without
authorizing publish. Independent SQLite connections cannot both claim intent.
Late publish observations never downgrade terminal/uncertain state.

ACK-loss tests resend the same event ID/sequence; mock commit-before-disconnect
returns its committed resume cursor. Wrong/future/pruned cursors fail closed.
Retry count per connection and reconnect delays are bounded. Capacity/low-disk
and synthetic SQLite failures roll back and disarm; queue overflow and shutdown
submission are bounded. Exclusive lock prevents concurrent managed Gateway
publication and concurrent CLI pruning. Correlated late conflicting results are
preserved as evidence without resetting RESULT_OBSERVED.

WSS tests cover authentication rejection, expired token, rotation, TLS trust and
hostname failures, redirect refusal without contacting the target, wrong protocol,
stale/expired/conflicting commands, heartbeat loss, ACK exhaustion and retryable
versus permanent Backend errors. Large astral-Unicode result forwarding verifies
UTF-8 wire-size handling. Parsing rejects binary/oversized/deep/duplicate-key JSON,
invalid Unicode/numbers and control identifiers with trailing newlines. No token,
raw message body or arbitrary server exception text is logged.

The five guarded ROS cases verify exact StepRequest publication and original
SUCCEEDED/FAILED/CANCELED result payload forwarding (three cases); cancellation
followed by terminal result and reconnect without duplicate publication; and
NOTIFY rejection plus coalesced current zone. Tests assert one StepResult
subscription and use localhost domain 199 with explicit opt-in. CancelResult
does not mark the parent step complete. Nullable/unmatched result IDs are covered
by protocol/store tests and remain explicitly uncorrelated.

Mocks cannot prove actual Backend durable ACKs, Agent acceptance, production DNS/
latency/load, hard power-loss guarantees, Nav2/camera coexistence or hardware safety.
The frozen volatile ROS interface has a pre-journal loss window. Backend must
implement the PROPOSED contract and uncertain-delivery reconciliation before
production arming. Hardware and production E2E remain DEFERRED.

## BE/FE handover preparation — offline documentation validation

Inspected commit `a9f6f31`, 2026-10-16. **Documentation validation only**: the
historical 248 package tests/build above were not rerun in this task. No dependency
installation, ROS initialization, network connection, Docker operation, runtime
database, media file or hardware action was required. Existing host Python
jsonschema/YAML libraries and PYTHONDONTWRITEBYTECODE=1 were used.

| Offline check | Actual result |
|---|---|
| examples/realtime.json | 21 complete envelopes pass unchanged runtime schema + validate(); all 13 message types covered |
| Committed fixture comparison | First 15 messages exactly equal the committed protocol examples |
| BE message direction/session and command policy | Applicable examples pass parse(); command deadlines/actions pass at their illustrative timestamp |
| Original result/cancel/zone payloads | Applicable examples pass runtime ros_payload() without rewriting |
| examples/media.json | Two metadata objects + four 200/201 receipts pass documentation schema; exact source fixture sizes/hashes/keys match |
| Actual upload serialization | Two passes through HttpsUploader with in-memory HTTPSConnection/token adapters; multipart metadata, binary bytes, filenames, MIME, length, key and parsed receipt match examples |
| Unicode idempotency vector | Compact ASCII-escaped identity bytes and SHA-256 match |
| STREAM example | Normalizer yields media_id=null; output has no file_path, binary upload example or fabricated media_id |
| examples/frontend.json | 24 proposed response bodies, one cancel request body and six application events pass documentation schema |
| FE privacy boundary | Examples contain no file_path/stream_url; two negative schema checks reject these fields in result_summary.output; raw result remains a separate private BE audit object |
| Schema self-validation | Existing realtime schema and new integration.schema.json pass Draft202012Validator.check_schema |
| Source defaults | Config and shipped YAML both keep upload/realtime/commands false, with URLs/token paths empty |

The upload adapter captures bytes in memory and returns a fixture receipt; it
does not send HTTP or retest TLS. FE schema validation proves internal consistency
of a PROPOSED application model, not BE acceptance or implementation. Equality,
checksums and transport/session rules were checked separately because JSON Schema
alone cannot establish those semantics. Runtime/source/config/tests remain unchanged.

Minimal schema/payload recheck from the repository root, using existing approved
Python libraries (do not install missing dependencies implicitly):

```bash
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=ros2_ws/src/robot_gateway python3 - <<'PY'
import json
from pathlib import Path
from jsonschema import Draft202012Validator, FormatChecker
from robot_gateway.realtime_protocol import validate

root = Path('docs/handovers/phase-2/examples')
schema = json.loads((root / 'integration.schema.json').read_text())
Draft202012Validator.check_schema(schema)
def check(name, value):
    Draft202012Validator(
        {'$ref': '#/$defs/' + name, '$defs': schema['$defs']},
        format_checker=FormatChecker()).validate(value)
for message in json.loads((root / 'realtime.json').read_text())['messages']:
    validate(message)
for case in json.loads((root / 'media.json').read_text())['cases']:
    check('uploadMetadata', case['request']['metadata'])
    for response in ('new_response', 'duplicate_response'):
        check('uploadReceipt', case[response]['body'])
frontend = json.loads((root / 'frontend.json').read_text())
for case in frontend['cases']:
    check(case['response_schema'], case['response'])
    if 'request_schema' in case:
        check(case['request_schema'], case['request']['body'])
for event in frontend['application_events']:
    check('applicationEvent', event)
print('Documentation schema examples: PASS')
PY
```

Source/content verification additionally decoded existing synthetic fixtures into
memory, called parse_result, compared exact SHA-256/keys, and intercepted actual
uploader serialization with unittest.mock.patch. No generated binary fixture was
written. Relative documentation links, JSON syntax, whitespace and Git scope were
also checked. Full real BE/FE acceptance remains the NOT RUN stages in
[integration-acceptance.md](integration-acceptance.md).
