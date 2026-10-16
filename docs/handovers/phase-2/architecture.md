# Architecture and inspected baseline

## M0 verified facts

Inspection date: 2026-10-16, Asia/Ho_Chi_Minh. Repository:
`/home/hsmibot/GFA26SE22-HSMIBot`; branch `feat/robot-gateway-media`; starting
revision `ae06747`; initial working tree clean. No AGENTS.md or existing gateway
was found. Existing packages use ament_python/ament_cmake; `robot_agent` uses
Python setuptools and pytest. Recent history uses scoped conventional commits.

Read-only Docker inspection of running `gfa26se22-hsmibot-ros` established:

| Host source | Container destination | Access |
|---|---|---|
| `<repository>/ros2_ws` | `/home/ubuntu/ros2_ws` | rw bind |
| `<repository>/deptrum_ws` | `/home/ubuntu/deptrum_ws` | rw bind |
| `<repository>/share` | `/home/ubuntu/share` | rw bind |
| `/tmp/.X11-unix` | `/tmp/.X11-unix` | rw bind |
| `<repository>/share/docker.xauth` | `/tmp/.docker.xauth` | ro bind |
| `/dev/bus/usb` | `/dev/bus/usb` | rw bind |

Network and IPC modes: host. Image: `gfa26se22-hsmibot-humble:aurora930`.
Container user: ubuntu; read-only Python probe confirmed UID 1000. Source manifest
and media directory are readable inside the container. No more-specific media
mount appears in `.Mounts`, so default media is inside the workspace bind.
Host media directory owner UID/GID is 1000, mode 0755; inspected existing MP4 mode
was 0600. No user image, video, face embedding, or secret was opened for inspection.

Container configuration had no HSMIBOT_MEDIA_DIR or HSMIBOT_STREAM_HOST entry;
presence only was reported. An already running Agent may have shell/process
overrides: its effective media/stream configuration is not established by that
probe. Confirm deployment configuration before enabling real uploads.

Python inside Docker is 3.10.12. ROS imports succeed after sourcing Humble.
pytest, YAML, colcon, and OpenSSL are available. Initial sandbox socket access
was denied; narrowly approved read-only Docker execution succeeded. No container
restart, device command, mount change, or privilege configuration change occurred.

## Frozen source contract

`StepResult.to_dict()` emits step_id/status/output/error. AgentNode wraps it with
workflow_id in JSON carried by `std_msgs/msg/String` on
`/robot_agent/step_result`, publisher depth 10. There is no step type or
storage_required field in successful capture outputs. Filter by SUCCEEDED and
output.action=CAPTURE_MEDIA, not by a nonexistent request field.

SNAPSHOT writes JPEG then flushes/fsyncs. VIDEO uses mp4v, releases and verifies
the file before success; requested duration is <=60 seconds. Both create their
final filenames before finishing, so directory discovery is not proof of a
completed capture. STREAM has no media_id and no file_path; it returns MJPEG
metadata, including an HTTP URL bound to the configured tailnet IPv4.

## Runtime choice

Use a separate gateway process inside the existing ROS container. This reuses
Humble, UID permissions, DDS discovery, and verified workspace/share bindings;
no new container or production runtime changes are necessary. Package imports do
not depend on Robot Agent, Nav2, cv_bridge, camera drivers, or I2C libraries.

```text
existing Agent -> unchanged String result topic -> gateway callback
  -> bounded validation -> SQLite durable inbox
  -> one upload worker -> validated descriptor -> HTTPS Backend
  -> Backend private originals + metadata + asynchronous derivatives -> FE

STREAM result -> durable DEFERRED announcement
  -> future approved Backend relay -> HTTPS authenticated FE live view
```

Callbacks perform bounded parsing and a small synchronous durable DB transaction,
never file hashing or HTTP. SQLite synchronous FULL deliberately favors durability;
slow/full storage can delay ingestion or cause an explicit rejected event. Health
logs expose rejected counts. There is no ROS acknowledgment back to Agent.

SQLite stores integration delivery state; Backend remains the source of truth for
workflow/business state. Media v1 introduced no command transport. M4 adds the
transport described below; no fleet entity, workflow executor or new Step Type exists.

File captures are rows in `jobs`. STREAM events live exclusively in
`announcements`, summarized as DEFERRED; they are never upload jobs. Admission
limits count jobs, announcements and orphan candidates together. Explicit
BEGIN IMMEDIATE transactions serialize capacity checks, deduplication, claims,
checksum pins and operator replay across independent SQLite connections/processes.
The one-second SQLite busy timeout bounds lock waits; a busy/full journal can
reject ingestion and increment the health counter. A worker flock additionally
prevents two managed uploader instances using the same state directory.

## Assumptions and boundaries

Production HTTPS API/auth, storage, FE auth, and Backend tailnet reachability are
unconfirmed. No Backend credentials or arbitrary upstream URLs are inferred.
The gateway has no production endpoint by default. Actual resource contention,
power-loss durability, browser playback, and hardware compatibility require later
authorized operational validation. M5 now adds optional map telemetry/read-only
catalog staging; see [M5 architecture](map-telemetry-integration.md). Active map/zone
activation and M6–M8 mapping lifecycle, enrollment and natural voice remain deferred.

## M4 implemented architecture

Baseline `d64f8d5`, branch `feat/robot-gateway-realtime`. No Backend service or
confirmed WSS endpoint exists in this repository. The client implements the
[PROPOSED protocol](realtime-gateway-contract.md) against a loopback mock.

```text
Backend Workflow Executor / durable state / NOTIFY
       ^                         | outbound robot-initiated authenticated WSS
       | reliable events + ACK   v
RealtimeSession (one asyncio I/O thread)
       <-> JournalWorker (one bounded queue and one SQLite thread)
       <-> realtime.sqlite3: inbox / executions / outbox / latest zone
       -> bounded publication queue -> existing GatewayNode executor timer
       -> commit PUBLISH_INTENT -> unchanged ROS step_request/cancel_request
existing Agent -> existing single step_result subscription
       -> Media v1 ingestion (unchanged journal/uploader)
       -> independent Realtime journal submission
existing cancel_result/current_zone -> Realtime (latest zone coalesced)
```

Realtime is lazy and optional. Initialization failure reports DEGRADED while
Media continues. WSS/auth/TLS failures do not modify Media states. New reliable
events and commands use a separate DB and lock in the persistent state directory.
There is no second Gateway node or duplicate StepResult subscription.

The ROS executor never waits for WSS or Realtime SQLite work. It consumes a
completed intent future, rechecks session/arming/deadline under a short publication
gate, publishes the original request and queues the publication observation.
Media's existing synchronous callback journal remains unchanged and can delay
the shared executor on slow storage; hard realtime latency is not claimed.

Transport receipt, publication intent, successful ROS publish and actual Agent
result are distinct facts. Restart/disconnect never republishes an inbox command.
RECEIVED becomes NOT_PUBLISHED; intent/published records become DELIVERY_UNCERTAIN.
Backend must reconcile uncertain execution. Global single-step admission and
per-execution tombstones prevent a fresh transport ID bypassing the guard.
Agent acceptance/readiness remains UNKNOWN: its frozen interface has no durable
acceptance ACK or queryable execution journal.

All original StepResults, including failure/cancellation and nullable identifiers,
are forwarded without invented fields. Only the outer envelope adds correlation;
unmatched evidence has correlation_id=null. CancelResult changes the cancellation
record, never declares the underlying step terminated. Current zone is a bounded
latest snapshot, not a reliable event history. FE communicates with Backend only.
