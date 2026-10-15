# Compatibility impact

## Changes Since Phase 1

All changes are confined to NEW `ros2_ws/src/robot_gateway/` and
`docs/handovers/phase-2/` files. No existing source, tests, Dockerfile, launch file,
Git ignore file, or startup script was modified.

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

The new Gateway journal has a transactional migration for the initial uncommitted
schema: legacy STREAM rows move out of jobs; a source-path index supports safe
discovery. Original keys, file jobs and attempt counts are preserved. This does
not modify Robot Agent storage or business contracts.
