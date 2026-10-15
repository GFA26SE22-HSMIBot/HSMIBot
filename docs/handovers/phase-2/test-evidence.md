# Test evidence — Media v1

Date: 2026-10-16 (Asia/Ho_Chi_Minh). Baseline revision ae06747 on
feat/robot-gateway-media. New Gateway changes are uncommitted.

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
