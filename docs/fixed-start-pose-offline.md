# Fixed START Pose — offline completion

Acceptance: **START_POSE_OFFLINE_PASS** for the requested software and ROS-free regression scope.
Physical localization and FULL Bringup runtime acceptance remain **UNVERIFIED**.

## Scope and baseline

The requested existing FULL files were found on `feat/full-bringup`, commit `b67472c`, rather
than the original worktree's `feat/capture-media`. Changes are isolated on `fix/fixed-start-pose`
in `/private/tmp/hsmibot-fixed-start-pose`. The original Robot worktree is unchanged. This task
does not merge the separate capture/telemetry branches or change Backend/Frontend repositories.

Reused: official `active-map.json` and its hashes, `start_pose:=auto`, existing START schema,
AMCL parameter-copy injection, FULL startup sequencing and delays, Gateway graph isolation,
Backend lease, motor bridge/watchdog and existing motion authority review. No second configuration
file, MQTT schema, Backend endpoint or alternative bringup was introduced.

## Fixes

- START validation is shared by launch and navigation admission. It rejects duplicate JSON keys,
  wrong schemas/maps, non-finite or incorrectly typed coordinates, invalid radians, invalid map
  metadata, non-regular START files and out-of-bounds/occupied/unknown cells.
- P2/P5 PGM, 8/16-bit samples, origin/resolution/rotation and image Y orientation are handled.
  Bounds are half-open; a conservative numerical edge check prevents an exact upper edge from
  rounding into the final cell. Occupancy uses the actual `negate`, `free_thresh`, `occupied_thresh`
  and strict comparisons from Nav2 Humble. It does not hard-code gray 205 as UNKNOWN.
- FULL automatic startup keeps diagnostics and manual `/initialpose` available when START is
  missing/invalid. It uses an unseeded parameter copy without fabricated coordinates. A valid
  START seeds AMCL only at bringup, not on subsequent Missions. Original Nav2 YAML is unchanged.
- An unsafe navigation bypass existed: the Gateway previously admitted a valid ROS motor/action
  graph without localization verification. It now requires current START/map validation,
  AMCL lifecycle ACTIVE, singleton AMCL publisher identity and a valid pose, fresh scan and TF, and an explicit
  operator assertion of physical scan/map alignment in this session. Both goal dispatch and
  motor-lease renewals fail closed without it. WAIT/non-motion effects keep their existing behavior.
- The additive internal ROS service `/full/verify_localization` (SetBool) confirms/revokes that
  operator assertion. It publishes no goal or motor command. `/full/localization_status` is a
  volatile observation. Neither changes MQTT v2 or Backend APIs.
- Confirmation is memory-only and resets on Gateway/AMCL restart, `/initialpose`, START/map change
  or evidence loss. Fresh signals alone cannot restore it. Physical relocation cannot be inferred
  reliably by software and requires operator revocation, reinitialization and a fresh check.
- `robot-status` separates START configuration, AMCL ACTIVE and localization readiness. File
  existence/TF alone and missing Gateway logs no longer count as success. `robot-up` explicitly
  reports localization as unverified pending physical confirmation.
- Gateway deployment retains its original sequence, journal and authority rules. The existing
  config/maps are additionally mounted read-only; required ROS message/service/PyYAML dependencies
  are declared. Rebuild/recreate the stopped Gateway before later live acceptance.

Map interpretation reference: [Nav2 Humble map_io.cpp](https://github.com/ros-navigation/navigation2/blob/humble/nav2_map_server/src/map_io.cpp).

## Files changed

- `.gitignore`: exclude site-measured `start-pose.json`.
- `ros2_ws/src/robot_agent/robot_agent/start_pose.py`: shared offline validator.
- `ros2_ws/src/navigation/launch/hsmibot_registered_map.launch.py`: validation and safe AMCL copies.
- `ros2_ws/src/bringup/launch/hsmibot_full.launch.py`: document localization admission requirement.
- `ros2_ws/src/robot_mqtt_gateway/robot_mqtt_gateway/localization.py`: evidence and session confirmation.
- `ros2_ws/src/robot_mqtt_gateway/robot_mqtt_gateway/full_ros.py`: navigation dispatch/lease gate.
- `ros2_ws/src/robot_mqtt_gateway/robot_mqtt_gateway/full_runtime.py`: separate graph/localization reporting.
- `ros2_ws/src/robot_mqtt_gateway/package.xml`, `docker/robot-mqtt-gateway.Dockerfile`: dependencies.
- `ops/bringup/hsmibot-containers.sh`: read-only existing map/config mounts.
- `ops/bringup/hsmibot-status.sh`, `ops/bringup/robot-up`: truthful readiness reporting.
- `ops/bringup/README.md`: physical measurement, verification, restart and relocation runbook.
- `ops/tests/test_start_pose_safety.py`, `ops/tests/test_full_bringup.py`: offline coverage.
- `ros2_ws/src/robot_mqtt_gateway/test/test_full_ros_and_transport.py`, `test_sensing.py`,
  `test_cancel.py`: admission integration and explicit localization fixtures.
- `docs/fixed-start-pose-offline.md`: this report.

## Executed offline verification

Isolated Python 3.14 environment: `/private/tmp/hsmibot-startpose-venv`, with PyYAML 6.0.3,
pytest 9.0.2, setuptools 80.9.0 and the existing MQTT test dependencies. Changed Python files
also parse under Python 3.10 grammar. Shell scripts pass the existing Bash syntax/executable checks.

```bash
TMPDIR=/private/tmp \
PYTHONPATH=ros2_ws/src/robot_agent:ros2_ws/src/robot_mqtt_gateway \
/private/tmp/hsmibot-startpose-venv/bin/python -m pytest -q \
  ops/tests --ignore=ops/tests/test_inspection.py \
  ros2_ws/src/robot_mqtt_gateway/test/test_full_ros_and_transport.py \
  ros2_ws/src/robot_mqtt_gateway/test/test_sensing.py \
  ros2_ws/src/robot_mqtt_gateway/test/test_cancel.py \
  --junitxml=/private/tmp/start-pose-portable-regression.xml
```

Result: **251 passed, 0 failed, 8 skipped; 206 subtests passed**. The eight skips explicitly
require real ROS 2 Humble launch/message packages, unavailable on this Mac. They are not passes.
The 25 START safety tests and 20 existing/extended FULL bringup tests pass within this count.
Actual shell status is tested with fake Docker/systemctl executables; no daemon or ROS node is started.

Coverage includes all requested cases: valid/missing/wrong-map/non-finite START, radians, exclusive
bounds, occupied/unknown cells, rotated-origin/pixel conversion, threshold equality/negate, AMCL
injection and original YAML preservation, absent/invalid START retaining manual initialization,
truthful status with ACTIVE/TF present, blocked unverified navigation and motor leases, evidence
loss, reset/restart and preservation of FULL sequencing and non-motion/cancel regressions.

Broader attempt: `ops/tests/test_inspection.py` fails on this macOS host because the existing
safe reader requires Linux `O_PATH`/`procfs`. Re-running that unchanged file on both baseline
`b67472c` (archived sources) and this worktree produces **the identical 42 failing test methods**,
reported by pytest as **81 failures including subcases**, with **37 passed and 37 passing subtests**
on each. These failures are not claimed fixed or passing and are excluded from the portable command.
Reports: `/private/tmp/start-pose-inspection-baseline.xml` and
`/private/tmp/start-pose-inspection-current.xml`.

An initial attempt also exposed the journal fixture's canonical-directory requirement under macOS's
default `/var/folders` temporary alias. Running with `TMPDIR=/private/tmp` resolves those fixture
failures without weakening production journal validation.

## Preserved state and live work remaining

- Official map YAML/PGM, `active-map.json`, original `nav2_params.yaml`, MQTT v2 schemas and
  example coordinates are unchanged. No production `start-pose.json` was created. No existing
  private evidence, untracked file (including `tructure"`) or original worktree file was removed.
- No Pi SSH, ROS/Docker/MQTT runtime, sensor, motor, navigation goal, live broker or project
  database operation was performed. No deployment is claimed.
- Later: rebuild/recreate the Gateway with the updated dependencies/read-only mounts; run the
  Linux/Humble-dependent checks; measure real START with motors disconnected; verify RViz scan/map
  alignment and TF; save the real pose and mark position/heading; restart FULL; verify automatic
  AMCL initialization; acknowledge the physical check; confirm status and existing bounded Mission
  admission/watchdogs. Check physical footprint/clearance separately; a FREE point is insufficient.
- The full ten-step operational procedure is in `ops/bringup/README.md`. No FULL Bringup or physical
  localization READY conclusion is justified until those live steps pass.

## PR validation against main

After the request to test everything and open a PR into `main`, `origin/main` at `74c71a9` was
merged into this branch without conflicts. Capture media and telemetry changes already on main
are included in the test target. The initial verification counts above describe `e57f157` before
that integration, not the complete repository suite.

The expanded run includes every Ops/MQTT test, broker/mock/vision suites, Robot Agent tests and
the legacy Gateway suite. On macOS the existing Linux `procfs`/`pidfd` cases cannot run successfully;
local HTTP/WSS fixtures also require permission to bind loopback sockets. Tests were additionally
run from the Agent package directory to use its existing relative config fixtures.

The expanded audit caught the new read-only pose subscription missing from the containment-test
allowlist. Only `localization.py` importing `PoseWithCovarianceStamped` is allowed, matching the
existing telemetry exception; velocity/hardware imports remain prohibited. A pre-existing Agent
test depended on a manually created `/tmp/test_zones.yaml`; it now creates its own synthetic
temporary fixture and does not overwrite any shared/private file or project map.

`.github/workflows/robot-offline-tests.yml` runs the full Ops/MQTT suites (including Linux-only
checks), broker/mock/vision tests, offline Agent steps/capture and legacy Gateway tests on
Ubuntu 22.04 with Python 3.10 and 3.13. It installs no ROS runtime, connects no broker, starts no
Docker container and uses no robot, project database or credentials. HTTP/WSS fixtures bind
loopback only; all data is synthetic. Official GitHub Actions are pinned to commit SHAs.

Ten Agent files requiring real ROS message/runtime/linter packages are explicitly excluded from
that workflow rather than being represented as passing; existing opt-in ROS tests remain skipped.
Generated ROS package lint tests likewise require the ROS/ament environment and are not covered
by the offline workflow. The workflow uploads JUnit reports and dependency versions for each
Python version. The PR's check results and validation description record the completed expanded
run; passing offline CI still cannot establish physical localization or FULL Bringup acceptance.

The first Linux run also found two fixture portability issues: Python 3.10 dotted-name mocking
requires explicit parent/submodule links in the fake ROS package, and a rename does not guarantee
a distinct ctime on every filesystem. The fixture now supplies those links without importing ROS;
the descriptor test still performs a real rename and verifies original bytes, with an explicit
ctime-change observation for deterministic change detection.

A real pre-existing legacy HTTPS upload bug was reproduced by a new deterministic unit test:
the last `HTTPResponse.read1` can close its socket after a successful `Connection: close` response.
The client then tried setting another timeout on the closed socket and incorrectly returned
`network_error`/RETRY_WAIT. It now stops reading once the response is closed, preserving all
existing TLS, receipt validation and timeout bounds. No MQTT v2 upload contract is changed.
