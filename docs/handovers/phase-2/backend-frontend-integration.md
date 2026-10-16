# Backend and Frontend handover

Status: PROPOSED APIs; Gateway MOCK INTEGRATION TESTED against loopback HTTPS/WSS.
Production Backend/browser and live relay integration remain unverified.

Implementation-ready kit: [handover and ownership/decisions](integration-handover.md),
[Backend realtime guide](backend-realtime-integration.md),
[Backend media guide](backend-media-integration.md),
[Frontend guide](frontend-integration.md), and [acceptance plan](integration-acceptance.md).
Complete examples and their validation boundaries are linked from those guides.
This document remains the cross-cutting media/relay overview.

For the complete `5813f4e` M0–M5 baseline also read the
[frozen action catalog](robot-action-catalog.md), [M5 contract](map-zone-contract.md),
[FE map guide](frontend-map-integration.md) and [navigation limitations](navigation-map-limitations.md).
The [fresh regression record](test-evidence.md#web-app-v1-final-integration-regression)
is synthetic/mock evidence, not a production BE/FE acceptance result.

## M4 Realtime v1 — PROPOSED Backend contract

Implement [realtime-gateway-contract.md](realtime-gateway-contract.md), including
its machine-readable schema and examples. The Gateway client is IMPLEMENTED and
MOCK INTEGRATION TESTED; the actual Backend WSS service is not implemented here.

Backend authenticates the single robot, owns one live session, persists reliable
events before ACK, maintains a per-stream committed cursor and reconciles uncertain
commands before authorizing more work. Backend owns Workflow Executor, business
validation, persistent workflow state, LOG_EVENT and PUSH_ALERT. Never dispatch
NOTIFY to ROS, equate transport ACK with execution success, or retry an uncertain
step under new identifiers to bypass deduplication.

FE obtains online/offline/DEGRADED state, step/cancel evidence and current-zone
snapshots through Backend's existing application transport. Backend's presence
timeout determines offline state. No FE-to-ROS or FE-to-robot WSS path is added.
Show DELIVERY_UNCERTAIN as requiring reconciliation, and show successful cancel
receipt separately from a terminal StepResult. Media availability remains a
separate pipeline from StepResult delivery. M4 does not relay MJPEG or binary media.

## Backend media pipeline

Implement the upload contract in [media-contract.md](media-contract.md). Authenticate
the one robot and authorize capture association with workflow runs/steps. Enforce
limits independently from the robot, verify content, and persist original binaries
in private S3-compatible or equivalent storage with metadata in a database.
Publish success only after durable original storage and idempotency bookkeeping.
Do not expose local filesystem paths, tailnet URLs, or robot credentials to FE.

Recommended metadata: Backend asset ID; source workflow/step/media IDs; mode;
checksum/size; original encoding/container/dimensions; actual and requested video
duration; frame rate/count; receipt timestamp; processing state; derivative keys;
authorization scope and retention/deletion state. Capture time is unknown unless
provided by a separately agreed trustworthy source.

Queue asynchronous, resource-limited processing for JPEG thumbnails, video posters,
and browser-compatible H.264 MP4/fast-start derivatives when required. Retain the
original mp4v file. Decoder/transcoder inputs are untrusted; sandbox processing and
apply duration/resolution/CPU/memory limits. Playback delivery supports HTTP Range.

Retention and privacy policy, including deletion of originals/derivatives and
idempotency tombstones, must be agreed. Gateway does not delete robot captures.

## PROPOSED FE APIs and events

- GET `/api/v1/media?workflow_id=...&step_id=...&cursor=...`: authorized paginated
  gallery with asset IDs and processing states.
- GET `/api/v1/media/{asset_id}`: metadata plus authorized original/thumbnail/
  poster/playback URLs when available. Short-lived signed URLs are acceptable;
  do not store them permanently in workflow results.
- Existing Backend notification mechanism (SSE/WSS, chosen by Backend):
  `media.available`, `media.processing_failed`, `media.deleted`, including
  schema_version, event_id, asset_id, workflow_id, step_id, processing_status.
  FE refetches metadata after notifications and on reconnect; events are hints,
  not the only source of truth. Transport is not implemented here.

FE components: workflow-step media attachments; Image Preview; recorded Video
Player; paginated Media Gallery; Live Camera panel. Display capture success
separately from upload pending/failed and processing pending/failed. Handle 401/403,
missing/deleted assets, expired URLs (refetch), and connection loss. Use Backend
media URLs, never robot file_path. A success StepResult does not mean media is
already available in Backend storage.

## Live MJPEG: conditional relay architecture

Existing source remains `http://<configured-Pi-tailnet-IPv4>:8081/stream` and is
started only by existing CAPTURE_MEDIA/STREAM execution. `/health` proves listener
response, not camera freshness. Existing server has no application authentication.

Backend tailnet reachability has NOT been verified; no Backend host or credentials
are available. Before selecting direct proxying, validate approved routing and
ACLs from the actual Backend environment without starting another camera process.

If reachable: one Backend relay upstream per robot camera, allowed only to the
exact configured Pi IPv4/port/path, no redirects or arbitrary client-supplied URL.
Tailnet ACLs restrict source access. Relay fans out frames with bounded viewers,
frame bytes, idle timeouts, reconnect backoff, and slow-viewer frame dropping.
Track fresh-frame timestamps; disconnect/reconnect after stale upstream closure.
Do not equate a stored STREAM result with a currently live source.

If unreachable: DEFER direct proxy deployment. Propose a separately approved
outbound media tunnel from a local relay to Backend (authenticated binary frames,
flow control, bounded buffering and reconnect), or a dedicated WebRTC transport
if product latency justifies it. Neither is implemented in Media v1. A control
WSS channel does not carry MJPEG automatically.

PROPOSED source registration: PUT `/api/v1/robot/live-source`, authenticated robot
metadata with workflow_id, step_id, protocol, stream_url, width/height/topic.
Current gateway only persists this announcement as DEFERRED; it does not call this
endpoint or infer authentication policy. STREAM has no media_id.

PROPOSED FE endpoints: GET `/api/v1/camera/live/status` and
GET `/api/v1/camera/live` (HTTPS multipart/x-mixed-replace, no-cache/no-store,
proxy buffering disabled). Use same-origin secure session cookies so an `<img>`
can authenticate without placing bearer tokens in query strings. Enforce viewer
authorization, CSP and session expiry. No direct HTTP tailnet URL in HTTPS FE.

Full STREAM integration requires an actual authorized Backend + browser E2E test.
No such test has occurred. No public MJPEG listener, recording, or new camera
subscription is introduced by this implementation.
