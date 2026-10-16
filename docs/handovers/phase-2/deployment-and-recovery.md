# Deployment, security and recovery

Status: M0–M5 tooling integrated in `5813f4e`; production deployment remains unverified and requires
separate approval. The [integration kit](integration-handover.md) lists deployment
inputs and staged feature gates; this documentation task installs nothing.

## Configuration and process

The existing ROS container is preferred: verified UID 1000 and workspace/share
binds allow source and default media access with no Docker changes. Gateway is
an independent process, never another Robot Agent. Media v1 subscribes only to
StepResults; optional M4 also bridges cancellation and current-zone topics.
Humble must be sourced; noninteractive Python without sourcing did not find rclpy.

The shipped `config/gateway.yaml` disables uploads. Set upload_url only after
Backend confirms the proposed protocol. Use a deployment copy of config, not a
secret-bearing tracked YAML. Example process commands for AFTER approval:

```bash
source /opt/ros/humble/setup.bash
source /path/to/approved/gateway-install/setup.bash
ros2 run robot_gateway robot_gateway_node --config /path/to/deployment/gateway.yaml
```

Or `ros2 launch robot_gateway gateway.launch.py config:=/path/to/deployment/gateway.yaml`.
Do not run those on the production ROS domain as part of development testing.

Default producer_media_root and media_root are `/home/ubuntu/ros2_ws/media` INSIDE
the ROS container. If running in a different namespace, set producer_media_root
to the exact emitted path root and media_root to its verified local equivalent.
Never copy the container path blindly into host configuration. Confirm actual
Agent process configuration; container Env alone does not establish overrides.

Default state_dir `/home/ubuntu/share/robot_gateway/state` lies on the verified
host share bind, already ignored by root Git rules. Queue survives container
recreation as long as that host storage is preserved. Keep it separate from media.
Directory must be owner-only (0700), owned by the gateway UID; files owner-only.
Do not put the queue under tracked package source or commit state/media/tokens.
Directory creation traverses descriptors without following symlinks; SQLite opens
through the pinned directory's Linux `/proc/self/fd` path. Initialization failures
close descriptors/connections. Gateway journal migration preserves file jobs,
attempts and keys while moving legacy STREAM rows into `announcements` atomically.

HTTPS uses system trust or explicit ca_file; no insecure TLS option exists. Token
file must be a regular non-symlink, single-link, owner-only file owned by the
gateway UID. Supply a scoped robot credential out of band and rotate by replacing
that file safely. Tokens are reread per attempt. Do not print process secrets.

## Resource controls

Defaults: 256 MiB max file, 32 KiB JSON input, 10,000 total jobs/orphan records,
64 MiB state high-water mark, 64 MiB required free space, one upload worker
(plus at most one short-lived deadline watchdog),
64 KiB upload/hash blocks, six attempts, 5-second connect and 15-second I/O timeout,
120-second transfer deadline, exponential backoff 2..300 seconds with jitter.
No entire MP4 is buffered. SQLite FULL/WAL writes persist event acceptance.
Journal/checkpoint and SQLite page limits complement the state admission check.
The high-water mark is an admission threshold, not an exact filesystem quota;
transaction/WAL overhead can briefly exceed it. Use an OS filesystem quota if a
hard byte ceiling is required. DNS resolution is subject to the OS resolver's
timeout policy; socket/transfer deadlines do not preempt getaddrinfo. The bounded
watchdog interrupts stalled sockets, including slow response headers.

Completed jobs are retained as deduplication tombstones and count toward limits.
STREAM announcements are stored separately and also count toward admission limits.
No automatic pruning exists; plan operator-reviewed retention before capacity.
Reject/health logs are rate-limited by event category and contain no raw event,
file path, stream URL, token, or server response body. Configure process/container
log rotation operationally; no production logger settings were changed here.

Media root traversal opens every directory with O_NOFOLLOW, then pins the file
descriptor. Reject traversal/outside roots, symlinks, nonregular files, hardlinks,
wrong owner, group/world writable files, extension/media_id mismatch, missing/
empty/oversized files, declared-size mismatch, and wrong JPEG/MP4 signatures.
Descriptor metadata is compared after hashing and after transfer; checksum is
pinned across attempts. In-place changes after Backend commit are flagged for
reconciliation, never silently declared uploaded. Backend checksum validation is
still required. Signature checks are not a full decoder; sandbox Backend decoding.

## Independent states and recovery

On accepted events, SQLite saves the normalized source evidence. Duplicates keep
the same key/budget. Worker claims one job and increments attempts before I/O.
Read/check/write operations use BEGIN IMMEDIATE before reads, rather than relying
on implicit transactions starting at INSERT/UPDATE. Capacity, duplicate ingestion,
claiming, checksum pinning and orphan resolution are atomic across connections.
Discovery uses an indexed source-path check within the same transaction as orphan
insertion. Network/file hashing never holds the DB transaction or ingestion lock.
The callback still performs synchronous durable journaling and can wait up to the
one-second SQLite busy timeout, plus filesystem latency; it is not hard realtime.
Only a validated Backend receipt establishes UPLOADED. Graceful shutdown stops
intake, finishes the bounded current transfer, and joins the single worker.
Unexpected worker/persistence errors stop the worker; health exposes
worker_alive=false. Operator repair/restart performs interrupted-job recovery.

On restart, UPLOADING becomes RETRY_WAIT unless its attempt budget is exhausted,
then FAILED. A lost HTTP response may therefore repeat the same request; Backend
idempotency must return the original asset. No exactly-once promise is made.
SQLite is not a replacement for storage backups or actual power-loss testing.

## Reconciliation tools

```bash
ros2 run robot_gateway robot_gateway_queue --config /path/to/config.yaml
ros2 run robot_gateway robot_gateway_queue --config /path/to/config.yaml --discover
ros2 run robot_gateway robot_gateway_queue --config /path/to/config.yaml --event-file /path/to/genuine-saved-result.json
ros2 run robot_gateway robot_gateway_queue --config /path/to/config.yaml --retry-key <existing-key>
```

Default CLI prints counts. --discover records flat-directory regular JPEG/MP4
candidates as RECONCILIATION_REQUIRED, without reading image/video content or
uploading them. Symlinks and known paths are skipped. Discovery is explicitly
operator-triggered, not a startup scan racing active camera writes.

A genuine saved event can resolve the matching orphan record, including at row
capacity, and enter normal validation. No metadata is inferred from filenames:
Agent truncates/sanitizes workflow/step names. If evidence cannot be recovered,
retain the candidate for manual reconciliation; never attach it to a guessed run.
Known missing/unsafe files need repair; explicit --retry-key preserves checksum
and attempts. Exhausted budgets cannot be reset by this tool. A changed checksum
requires Backend/operator investigation rather than a new identity generated here.

Ordinary volatile ROS delivery cannot replay results emitted during downtime.
There is also a crash window before SQLite acceptance, and rejection on full
storage has no publisher acknowledgment. Saved Backend event evidence can be
replayed through the CLI; without evidence, discovery only identifies candidates.
A durable end-to-end event source still requires producer-side support. M4 can
replay events accepted into its journal, but cannot recover ROS events missed
before acceptance or emitted while the Gateway is down.

## M4 optional runtime and configuration

The shipped switches are `realtime_enabled: false` and `commands_enabled: false`.
`realtime_url`, `realtime_token_file` and `realtime_ca_file` are empty. No socket
or request publisher is created when Realtime is disabled. Enabling commands
requires enabled Realtime, a verified WSS endpoint/private credential, authenticated
session and successful resume. No production URL has been selected.

The existing Docker image/interpreter was not changed. WSS/JSON Schema are optional;
tests use `/tmp/robot-gateway-m4-venv` inside the existing container. Exact optional
pins and transitive dependencies are in `requirements-realtime.txt`. A future
approved deployment must provision that dependency closure with Python 3.10+ and
the matching ROS environment. Installing the ROS package with colcon alone does
not install Python optional extras. Missing/wrong dependencies report controlled
Realtime unavailability and leave Media running. Never install them globally or
restart production services as an implicit test step.

For development only (already performed inside Docker):

```bash
python3 -m venv --system-site-packages /tmp/robot-gateway-m4-venv
/tmp/robot-gateway-m4-venv/bin/python -m pip install -r /home/ubuntu/ros2_ws/src/robot_gateway/requirements-realtime.txt
```

These instructions are not production deployment approval. Continue sourcing
Humble and invoke the venv Python explicitly for build/tests, preserving sourced
PYTHONPATH. Test/build/install/log paths are exclusively under container `/tmp`.

WSS verifies certificates and hostname, rejects every HTTP redirect, disables
automatic proxies and compression, and never places tokens in URLs. Credentials
use the same private no-follow file reader as Media; no tokens/raw frames/server
bodies are logged. Rotation is detected within the poll interval (default 1 s)
and reconnects; auth failures block retries of the same credential until it changes.
Configuration/certificate/protocol faults can require repair and process restart.
Token expiry is supplied by authenticated Backend negotiation; validate clock
synchronization operationally. No enrollment or token-issuing API is implemented.

## M4 limits, delivery and recovery

Defaults: 64 KiB WSS messages, 32 KiB original ROS event input, depth 16 / 4,096
JSON nodes, 64 journal work items, two publication queue slots, one reliable event
in flight, 16 received WSS frames, 32 KiB transport write high-water mark, two
heartbeat misses, 10 s heartbeat/ACK/connect timeouts, 5 s close timeout, 1..60 s
reconnect with jitter, five event sends per connection, 30 s command TTL/skew.
Zone intake coalesces before journaling and persists/sends at most once per second.
There are two dedicated Realtime threads and at most one DNS executor thread.
OS DNS/filesystem stalls are not preemptible hard deadlines; clean shutdown drains
accepted journal work and may wait for OS I/O. No hard realtime promise is made.

`realtime.sqlite3` resides in the existing persistent state_dir alongside Media's
independent DB. WAL/FULL, explicit immediate transactions, owner-only no-symlink
paths and `realtime.lock` protect durability and one managed Realtime publisher.
Startup recovers RECEIVED to NOT_PUBLISHED, and intent/published to
DELIVERY_UNCERTAIN, without enqueueing any ROS publication. Results accepted
durably may replay with the same stream/sequence/event ID; Backend must commit
before ACK and return its actual contiguous cursor. A new state directory creates
a new stream and loses local dedup evidence: never erase/replace it as recovery.

Admission defaults: 10,000 inbox+outbox rows, 32 MiB realtime DB/WAL high-water mark,
64 MiB required free space. New command admission reserves room for state events.
These are admission limits, not a hard filesystem quota. Disk-full or work-queue
overflow disarms commands and reports degraded health. ROS lacks producer ACK;
events not accepted durably can be lost. Do not claim lossless end-to-end delivery.

Queue CLI additions (no connection or ROS publication):

```bash
ros2 run robot_gateway robot_gateway_queue --config /path/to/config.yaml --realtime-status
ros2 run robot_gateway robot_gateway_queue --config /path/to/config.yaml --realtime-prune-acked
```

Pruning requires exclusive realtime.lock and removes only the contiguous ACKed
prefix older than `realtime_ack_retention` (default one day). It preserves inbox
and execution tombstones, does not vacuum, and makes Backend rewind below the
pruned cursor a RESUME_GAP requiring investigation. Status opens the journal but
does not recover/dispatch commands. No automatic tombstone deletion or uncertain
command reset exists. Plan reviewed archival before capacity; stop the independent
Gateway under approved supervision before maintenance. Inspecting status may
initialize an empty journal in the chosen state_dir; use the correct deployment
configuration rather than a temporary replacement path.

Before command arming, establish Agent idle state and sole ownership of request
topics operationally. The frozen Agent has no durable acceptance/query contract.
Other ROS writers, Agent RAM dedup loss on restart, and stale results cannot be
solved by the Gateway journal alone. Backend must serialize commands and reconcile
DELIVERY_UNCERTAIN; it must never silently reissue an uncertain physical operation.
Disconnect/shutdown intentionally does not stop a running Agent step. A successful
CancelResult is request-handling evidence, not proof of step termination.

## Test data and commit hygiene

Synthetic JPEG/MP4 bytes are source-encoded in test/media_fixtures.py and decoded
only into pytest temporary directories. No `.jpg`, `.mp4`, user media, runtime DB,
credential, cache, or build output belongs in the proposed commit. The initial
binary synthetic fixtures were removed during Gate C to meet this requirement.

Rollback: stop only the separately started Gateway process and disable its
supervision. Preserve queue and captures. No Phase 1 code or Docker settings need
reverting; Agent functionality continues independently. Never stop robot processes
or delete user data as an automated rollback step.

## M5 map telemetry and staged catalogs

See [map telemetry deployment](map-telemetry-integration.md) for verified source
files, historical graph observations, configuration limits and independent maps.sqlite3.
Both map_telemetry_enabled and catalog_sync_enabled ship false; map_id and
map_catalog_file are empty and must be explicitly bound to the actual deployment.
Do not assume Nav2 launch default map_01 equals World Model map_classroom_2.

M5 uses existing WSS auth/session with explicit map_zone_v1 opt-in, no new endpoint,
and packaged separate schema/examples. Gateway manifest adds nav_msgs,
geometry_msgs and tf2_ros_py; no new Python pin, production install or restart was
performed. The existing development venv was reused for isolated tests/build.

maps.sqlite3 stores one compressed snapshot and <=128 staged decisions in the
private persistent state_dir, never in active World Model storage. Preserve its
identity/hash evidence. Current command/result/media journals and worker locks
remain unchanged. Low free space/invalid sources produce independent M5 health
diagnostics; do not clear M4 uncertainty by deleting any integration state.

Catalog staging is not activation. No CLI/API applies a staged map, zone, endpoint
or navigation restriction. No automatic map load, file overwrite, localization
reset, Nav2/SLAM restart or robot movement is part of M5. Those actions remain
BLOCKED pending separate approval and a reviewed activation/recovery design.

## Web App v1 deployment gaps — 5813f4e

Fresh isolated regression and two-package build PASS do not provision a permanent
runtime. The [action catalog](robot-action-catalog.md) lists per-action prerequisites;
[handover D01–D18](integration-handover.md) assigns integration decisions.

| Area | Verified state / required deployment work |
|---|---|
| ROS/Python | Humble on Ubuntu 22.04/Python 3.10.12; existing development venv uses system site packages so sourced rclpy is available. Select and test an approved permanent interpreter/image; do not copy host Python environments into Docker |
| Realtime dependency closure | Existing test venv has websockets==16.1.1 and jsonschema==4.25.1 with all seven pins in requirements-realtime.txt. Transport rejects a different websockets version. Colcon alone does not install optional pip extras; make provisioning reproducible under separate approval |
| Optional imports | Disabled Media-only Gateway starts without WSS/jsonschema; realtime imports jsonschema when enabled and WSS transport checks websockets. M5 requires the realtime schema dependency plus ROS nav_msgs/geometry_msgs/tf2_ros_py. Disabled feature flags are not dependency installation |
| Temporary venv/install | `/tmp/robot-gateway-m4-venv` and `/tmp` test installs are disposable, not supervised production deployment. Generated console-script shebang must select the approved interpreter; sourcing ROS alone does not select that Python |
| Agent manifest | Frozen package.xml declares ROS core/Nav2/TF, serial and YAML, but does not fully declare sensor_msgs/cv_bridge/OpenCV imports or smbus2 and external audio executables; it also lacks an explicit ament_python buildtool dependency. Current provisioned environment builds/tests, but manifest-only clean-image reproducibility is incomplete. Do not fix Phase 1 files in a documentation commit |
| Docker recipe | Tracked Dockerfile is not a complete recipe for all finalized Agent audio/vision and Gateway optional dependencies. Existing image availability does not prove a clean rebuild provisions them; no Dockerfile change is authorized here |
| Vision assets | Vision venv/models/private gallery are intentionally ignored deployment assets. Provision versioned models, runtime wheels, fingerprints and consent-controlled gallery out of band; never commit biometric embeddings, real images or secrets. Unit tests use fakes and do not prove real models load |
| Independent vision workers | Agent subscribes to person/face/recognition/motion result topics; it does not start those workers. Existing scripts under ros2_ws/vision/scripts need separately reviewed supervision, approved interpreter/models, frame source and resource budget. Face/recognition worker options default disabled; do not infer all modes are live from Agent availability |
| Audio/sensing/camera | Existing I2C/serial/ALSA/ROS producers require approved access and provisioning. WonderEcho presets, separate dynamic eSpeak/ALSA and physical playback verification are distinct. Nothing in this handover opens a device or starts a producer |
| Configuration | Use private deployment config and credentials outside tracked source. All five flags remain false; upload/realtime URLs, token paths, map_id and map_catalog_file are empty. Verify existing media/share bind views, owner UID/mode, persistent state and clock sync before any opt-in |
| Backend services | Real WSS/HTTPS URLs, scopes, issuer/rotation, TLS/proxy policy, durable DB/object storage, ACK/cursors and uncertainty runbook are unconfirmed. No production endpoint/credential is fabricated |
| Frontend/live | BE-authorized projections, browser media derivatives/Range/auth and tailnet relay are PROPOSED; no FE-to-ROS link or automatic MJPEG tunnel exists |
| Navigation safety | map_classroom_2 is available; actual active map/TF/path identity must be verified. Gray-205 policy and boundary enforcement remain undeployed. See navigation-map-limitations.md before physical navigation |

Media, realtime and map journals are independent; operational storage/retention,
backups, log rotation, capacity alarms and graceful supervision need ownership.
Media upload status is not streamed over WSS. DELIVERY_UNCERTAIN has no manual
clear/reset API: preserve evidence and escalate rather than deleting a journal or
reissuing a physical action. Staged catalogs never activate automatically.

Future activation requires explicit contract sign-off, reproducible provisioning,
synthetic staging BE/FE acceptance and separately approved physical E2E/release.
No installation, service restart, configuration enablement or hardware operation
is performed by this documentation update.
