# Test evidence — Web App v1 M0–M5

Latest integrated baseline: `5813f4e`, tree
`bd88573d61a58f51b5a6450aa5627cb7890780cf`. Read the
[fresh integration record](#web-app-v1-final-integration-regression),
[separate stress evidence](#separate-m5-full-size-synthetic-wss-stress) and
[evidence boundaries](#evidence-classes-and-runtime-safety-findings).
The milestone records below retain their historical counts, branch names and
then-uncommitted status statements; those are not the current Git status.

Historical Media v1 evidence: 2026-10-16 (Asia/Ho_Chi_Minh). Baseline revision ae06747 on
feat/robot-gateway-media. New Gateway changes are uncommitted.

That baseline was subsequently committed as `d64f8d5`. The separate M4 evidence
below describes that historical realtime branch and its changes.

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

## M5 Gate C — final implementation evidence

Baseline `2cc2835`, branch `feat/robot-gateway-map-zone`, 2026-10-16. Status:
IMPLEMENTED / UNIT TESTED / MOCK INTEGRATION TESTED / ROS INTEGRATION TESTED;
**READY TO REVIEW**. Active map/zone activation is BLOCKED. Backend map storage/
protocol, Frontend dashboard and physical deployment remain PROPOSED/unverified.
No HARDWARE E2E PASS is claimed.

| Final check | Actual result |
|---|---|
| Initial M5 focused run | 50 passed, one fixture-alias failure; fixture copied to represent independent BE payload |
| First ROS/WSS focused run | 53 passed, one M4-priority failure; fixed extension scheduling until core outbox drains |
| Expanded focused run | 58 passed, zero failed/skipped, 4.73 s |
| Final audit A -> B -> A regression | Separate immutable transfer_id added; final focused suite **59 passed**, zero failed/skipped, 4.73 s |
| Final Gateway package build | **1 package finished**, exit 0, **1.68 s** |
| Final full package suite | **307 passed**, zero failed/errors/skipped, **29.89 s** |
| Baseline regressions | All **248** unchanged tests pass: **143 Media +105 M4** |
| New M5 cases | **59**: 56 model/catalog/extension unit cases, two loopback WSS cases and one synthetic ROS/WSS case |
| Packaging/defaults | Separate map-zone-v1 schema and 12 examples packaged; all five feature flags false; map_id/catalog file empty |
| Compatibility audit | Phase 1/Agent/nav/SLAM sources unchanged; original M4 schema/examples, Media modules and 248 baseline tests byte-identical |
| Artifact boundary | Build/install/log/XML/ROS logs and all generated state under container /tmp; no production install/restart or dependency installation |

| M5 module | Passed |
|---|---:|
| test_map_models | 27 |
| test_map_catalog | 20 |
| test_map_extension | 9 |
| test_map_wss_ros | 3 |
| Total M5 | **59** |

Coverage: rotated grid origin/cell centers, unknown/free/intermediate/occupied bytes,
geometry/content hashes excluding volatile stamps, malformed/oversized grids, yaw,
stale/future/zero/missing/wrong-frame TF, path validation/downsampling/empty state,
trail sampling/retention/time rollback/map reset; exact existing World Model export,
polygon self-intersection/degeneracy, endpoint/group/ID/schema constraints, semantic
and snapshot version conflicts, duplicate/stale proposals, private state/symlink/
low-space rollback, restart cache/decision persistence and 128-decision capacity.

Transport cases validate all twelve new message types, no M5 traffic before opt-in,
M4-only Backend compatibility, bounded queue/coalescing, exact multi-chunk recovery,
stable packet IDs/timestamps after lost ACK/restart, M4 outbox priority and separate
M5 retry exhaustion. A -> B -> A regression proves repeated content hashes cannot
reuse an earlier observation's immutable transfer/packet identity, even when B is
not polled between changes. M5 does not consume command/result durable sequences.

Isolated ROS case creates Gateway and synthetic map/path/TF publishers only, domain
199 + localhost + explicit guard. Verifies original map QoS, live/stale pose, planned
path WSS serialization, snapshot transfer, disabled commands and exactly one
StepResult subscriber. No Agent, Nav2, SLAM, motor, camera, sensor/GPIO/I2C process
is constructed or invoked. Missing live map/TF/path production publishers were not
started to satisfy the test; that availability remains a deployment limitation.

Exact focused command:

```bash
docker exec -e PYTHONDONTWRITEBYTECODE=1 -e ROS_DOMAIN_ID=199 -e ROS_LOCALHOST_ONLY=1 -e ROBOT_GATEWAY_ISOLATED_TEST=1 -e ROS_LOG_DIR=/tmp/robot-gateway-m5-ros-log gfa26se22-hsmibot-ros bash -c 'source /opt/ros/humble/setup.bash && cd /home/ubuntu/ros2_ws/src/robot_gateway && PYTHONPATH="$PWD:$PYTHONPATH" /tmp/robot-gateway-m4-venv/bin/python -m pytest -q -p no:cacheprovider test/test_map_models.py test/test_map_catalog.py test/test_map_extension.py test/test_map_wss_ros.py --junitxml=/tmp/robot-gateway-m5-focused.xml'
```

Exact final build/full regression commands:

```bash
docker exec -e PYTHONDONTWRITEBYTECODE=1 gfa26se22-hsmibot-ros bash -c 'source /opt/ros/humble/setup.bash && /tmp/robot-gateway-m4-venv/bin/python /usr/bin/colcon --log-base /tmp/robot-gateway-m5-build/log build --base-paths /home/ubuntu/ros2_ws/src/robot_gateway --packages-select robot_gateway --build-base /tmp/robot-gateway-m5-build/build --install-base /tmp/robot-gateway-m5-build/install --event-handlers console_cohesion+'

docker exec -e PYTHONDONTWRITEBYTECODE=1 -e ROS_DOMAIN_ID=199 -e ROS_LOCALHOST_ONLY=1 -e ROBOT_GATEWAY_ISOLATED_TEST=1 -e ROS_LOG_DIR=/tmp/robot-gateway-m5-build/ros-log gfa26se22-hsmibot-ros bash -c 'source /opt/ros/humble/setup.bash && source /tmp/robot-gateway-m5-build/install/setup.bash && /tmp/robot-gateway-m4-venv/bin/python /usr/bin/colcon --log-base /tmp/robot-gateway-m5-build/log test --base-paths /home/ubuntu/ros2_ws/src/robot_gateway --packages-select robot_gateway --build-base /tmp/robot-gateway-m5-build/build --install-base /tmp/robot-gateway-m5-build/install --event-handlers console_direct+ --return-code-on-test-failure --pytest-args -q -p no:cacheprovider'

docker exec -e PYTHONDONTWRITEBYTECODE=1 gfa26se22-hsmibot-ros bash -c 'source /opt/ros/humble/setup.bash && source /tmp/robot-gateway-m5-build/install/setup.bash && /tmp/robot-gateway-m4-venv/bin/python /usr/bin/colcon test-result --test-result-base /tmp/robot-gateway-m5-build/build --verbose'

git diff --check
git --no-optional-locks status --short --untracked-files=all
git diff --stat
```

XML: `/tmp/robot-gateway-m5-build/build/robot_gateway/pytest.xml` inside Docker;
focused XML `/tmp/robot-gateway-m5-focused.xml`. Build emitted only expected
byte-compilation-disabled warnings. Existing disposable dev venv was reused;
new ROS dependencies were already available. Nothing was installed in production.
Additional installed-package checks validate schema/examples and false defaults.
AST/JSON/local-link/whitespace/Git/artifact checks pass; unrelated tructure" hash
is preserved. Mock BE persistence is in memory: real durable map storage, actual
provider identity/QoS, hardware CPU/RSS/nav coexistence, browser rendering and active
configuration application are not demonstrated by this evidence.

## Web App v1 final integration regression

Date: 2026-10-16, Asia/Ho_Chi_Minh. Fresh tests ran against the pending merge on
`integration/webapp-v1-robot`, HEAD `f0027a2`, MERGE_HEAD `0115b28`, staged tree
`bd88573d61a58f51b5a6450aa5627cb7890780cf`. The operator subsequently completed
merge commit `5813f4e` with those parents and that exact tree. This documentation
update verified that ancestry/tree; it does not imply tests were rerun after the
merge commit or during documentation editing. No runtime source changed.

| Suite | Passed | Failed/errors | Skipped | Pytest duration |
|---|---:|---:|---:|---:|
| Complete Robot Agent | 270 | 0 | 1 | 5.68 s |
| Gateway Media M0–M3 | 143 | 0 | 0 | 14.19 s |
| Gateway Realtime M4 | 105 | 0 | 0 | 10.55 s |
| Gateway Map/Zone M5 | 59 | 0 | 0 | 5.81 s |
| Vision automated suite | 26 | 0 | 0 | 0.55 s |
| Total | **603** | **0** | **1** | |

604 cases collected; 603 passed and one existing Agent copyright case skipped
because generated source has no copyright header. Agent flake8/pep257 passed.
Two Agent warnings: `SelectableGroups dict interface is deprecated. Use select.`
Both arise during flake8 dependency discovery. Gateway retains the historical
307-pass baseline (143+105+59), with no skipped cases. Do not add the separate
eight stress scenarios to the 603 pytest total.

Colcon built **robot_agent and robot_gateway**, two packages PASS, exit 0,
reported 1.97 s (2.267 s outer invocation). Byte-compilation-disabled warnings
were expected from PYTHONDONTWRITEBYTECODE=1; neither package build failed.
Build/install/log/pytest state remained under container
`/tmp/webapp-v1-regression-wlbbmb6h`; tests used existing Python 3.10.12 at
`/tmp/robot-gateway-m4-venv/bin/python`, sourced ROS Humble, ROS_DOMAIN_ID=199,
ROS_LOCALHOST_ONLY=1 and ROBOT_GATEWAY_ISOLATED_TEST=1. Each suite had a bounded
180 s timeout (Agent/build 300 s), with a 10 s termination grace. Pytest cache
was disabled and temporary basetemp/TMPDIR/ROS_LOG_DIR were explicit.

Source inspection verified fake navigation for Agent node fixtures, injected
hardware-action backends, fake TTS runners, synthetic images/vectors and isolated
Gateway Fake Agent/map/TF/path publishers. Extra Python safety guards generated
28 process reports: zero blocked device-open attempts, zero prohibited hardware/
audio process launches, zero remote connects; 124 loopback connects observed.
Guards are additional Python-level evidence, not a kernel-level I/O audit. No
production Robot Agent, Nav2, SLAM or physical driver was launched. Domain 199
was empty before/after; no test processes remained. Evidence artifacts remain
in temporary storage for review; no production journal/media/gallery was used.

Protocol/packaging checks passed: three schemas self-validated; 15 packaged M4 and
12 M5 examples; 21 BE handover realtime envelopes/eight original ROS payloads;
two media metadata objects/four receipts, fixture hash/size/idempotency and Unicode
key vector; STREAM absence of file identity; 24 FE responses/one request/six events;
four packaged protocol files and two installed config files matched source; two
Gateway entrypoints referenced the explicit development interpreter. All five
Config/YAML feature flags were false, production URLs empty, and four Backend-owned
notification variants rejected. Static syntax checked 136 tracked Python files;
62 relative documentation links resolved at the time of the regression.

Auxiliary validation scripts needed corrections for an invalid in-memory Config
(commands true/realtime false, correctly rejected), Git's quoted unusual filename
and a process scan matching its own inspection shell. Corrected checks passed;
there were no pytest product failures or source/test fixes.

Git verification: 148 staged files, no conflicts/unstaged changes, index exactly
`0115b28`; Agent tree identical to `ae06747`, Gateway/Nav2/SLAM identical to
`0115b28`. Unrelated `tructure"` remained the only untracked file, SHA-256
`a3d4df27ccadbd4b6f2ef8c56a15f65e1606ee2197b14f7c42ef4a260e9babbd`.
The pre-existing `robot_gateway/realtime_journal.py:56` blank-line-at-EOF warning
was recorded separately, not treated as a functional failure or silently fixed.

Raw evidence: container directory above; host copy
`/tmp/webapp-v1-regression-report-8tdt4nos` contains results.json (exact argument
vectors/timeouts), summary.json, XML/logs for all five suites, build.log,
contract-validation JSON, safety/cleanup and Git integrity reports. These absolute
paths are ephemeral audit locations, not repository assets or a durable CI archive.
Archive sanitized reports through the agreed release evidence process before they
expire; do not add runtime DBs, fake credentials or generated media to Git.

## Separate M5 full-size synthetic WSS stress

Provenance: separately completed stress report explicitly supplied/confirmed by
the operator for committed M5 `0115b28`, whose runtime is unchanged in `5813f4e`.
**Eight stress scenarios PASS**. This documentation task did not rerun the stress
harness. The summary is distinct from the 603-case integration regression and
from committed test/test_map_wss_ros.py unit/mock integration coverage.

Reported scope: synthetic valid occupancy arrays on **373x459**, **512x512** and
**1024x1024** grids, including sufficiently high-entropy data for multiple 8 KiB
compressed chunks; complete reconstruction, exact decompressed cell equality and
SHA verification; chunk/ACK progression, retry/reconnect and M4 priority behavior.
These are synthetic/mock WSS transport/load results, not real
house-map complexity, production BE durable storage, browser rendering, physical
TF/path E2E or navigation safety. No new retry/priority behavior is introduced.
The implementation's same-session bulk scheduling and separate M5 ACK semantics
remain those in map-zone-contract.md; no partial-chunk resume or hard realtime
latency guarantee is inferred. Per-scenario timings, chunk counts and CPU/RSS peaks
are not reproduced here because the supplied summary does not contain them.
Retain the original stress report for those measurements; do not invent metrics.

## Evidence classes and runtime safety findings

| Evidence class | Available evidence | What it does not certify |
|---|---|---|
| Unit/pure/mock tests | Source validators, queue/state/security algorithms, fake navigation/audio/sensors and synthetic vision; included in the suite totals | Physical devices, calibrated sensors, actual speech or navigation safety |
| Synthetic ROS/WSS | Isolated lifecycle and synthetic map/TF/path plus Fake Agent ROS and loopback TLS suites; operator reports Smoke Tests 1/2 PASS | Actual robot localization/odometry, live Nav2/camera coexistence, real BE/FE |
| Offline saved-map Map Server | Operator-reported Smoke Test 3 PASS using one isolated standalone Nav2 Map Server and saved map_classroom_2; no navigation/localization/hardware | Active production map identity, house containment or physical telemetry E2E |
| Map semantics/boundary audit | Gray-205 intent unresolved; operator visually accepted draft boundary and T1–T4 as prohibited external; illustrative inset only | Deployed keepout/geofence, certified footprint clearance or authorization to navigate |
| Synthetic full-size WSS stress | Separate operator report: eight scenarios PASS at three sizes, multi-chunk/SHA/ACK/retry/reconnect/priority | Production load/SLA, real Backend persistence or browser behavior |
| Physical robot E2E | Earlier Phase 1 capture/audio evidence is historical/operator-supplied; no fresh physical integration regression in this record | Full physical M5 telemetry, geofence, autonomous coverage, realtime collision-avoidance enhancements or arbitrary WonderEcho TTS |
| Production Backend/Frontend E2E | **NOT VERIFIED**; contracts PROPOSED, no production endpoint/credential or deployed browser acceptance established here | Production readiness; a mock PASS cannot replace this gate |

The saved map has 373x459 cells, .05 m resolution and origin [-7.89,-11.9,0].
Current YAML classifies its 99,790 gray-205 pixels as FREE. No threshold/map change
or boundary enforcement is deployed. Operator visual acceptance does not certify
physical walls or the illustrative safe-area inset. The authoritative limitation
record and future simulation gate are in navigation-map-limitations.md.

## Final documentation-only validation at 5813f4e

The final handover task validates JSON syntax, all packaged/doc schemas and
examples, new source-derived action requests, relative Markdown links, documentation
whitespace and file scope. It does not rerun the 603 runtime cases, install anything,
start ROS nodes, or claim new physical/production E2E evidence. Validation results
and exact documentation diff are reported for operator review; no commit is made.

Documentation validation result (2026-10-16): **PASS**. Three unchanged schemas
self-validate; 15 packaged M4, 12 packaged M5 and 21 handover realtime messages
validate. Two media metadata/four receipts match synthetic fixture hash/size/key;
24 FE responses/one request/six events validate. New robot-actions.json has 20
valid request cases covering all 11 allowlisted action pairs, exercised with pure
handlers and explicit injected fakes (no actual sleep, ROS initialization, device
adapter or network); both Backend-owned NOTIFY examples reject as intended,
including legacy UnconfiguredNotificationAdapter failure. These are documentation
checks, not 22 additional production or integration-regression passes.

All five documentation JSON files and 17 fenced JSON blocks parse. Two full wire
envelopes validate directly; 13 payload excerpts validate using matching existing
message-type fixture headers, not arbitrary headers or claimed standalone wire
messages. The inline capture/receipt also validate. An older inline receipt's
prose checksum placeholder was replaced by the existing synthetic JPEG hash and
its size aligned to 647 bytes; no runtime contract was changed. An initial
excerpt-validation wrapper needed type-specific correlation/sequence headers;
that was a checker correction, not a Gateway defect.

133 relative file links and four heading links resolve. Documentation whitespace
(including new untracked documents) passes; all changed/new repository files are
inside docs/handovers/phase-2/. Index is unchanged, and every tracked file outside
that directory is byte-identical to 5813f4e. Original tructure" hash and the existing
realtime_journal.py EOF warning remain unchanged. No runtime suites/hardware tests
were rerun, dependencies installed, service/configuration activated or commit made.
