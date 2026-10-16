# Frontend implementation guide

All application APIs/events below are **PROPOSED**, owned by BE/FE and unimplemented
in this robot repository. They are a concrete starting contract requiring D11
sign-off, not confirmation that routes exist. FE never connects to robot WSS/ROS
and never receives robot credentials, file_path or tailnet stream_url.

Current Robot integration baseline is `5813f4e`, M0–M5. Use the
[action catalog](robot-action-catalog.md) for actual request parameters/results and
cancel limits; [M5 map guide](frontend-map-integration.md) for map/pose/path/trail
and staging; [navigation limitations](navigation-map-limitations.md) before showing
any safe-area/boundary overlay. Robot functionality does not imply BE routes exist.

Complete request/response/event examples: [frontend.json](examples/frontend.json).
They validate against the documentation-only [schema](examples/integration.schema.json).
They are application projections, not replacements for frozen StepResults or WSS.
The workflow `result_summary` is an authorized, sanitized BE projection: strip
file_path, stream_url, secrets and other private action output using an explicit
per-action allowlist. BE retains the unmodified original result privately for
audit; never send that raw object to FE. The projection preserves execution status
and permitted capture metadata without changing the stored Agent contract.

## Proposed routes and minimum behavior

| Method / relative route | Request / success response |
|---|---|
| GET /api/v1/robot/status | Authenticated session; robotStatus projection |
| GET /api/v1/workflows/{workflow_id}/steps/{step_id} | workflowStep projection with delivery/execution/cancel evidence separately |
| POST /api/v1/workflows/{workflow_id}/steps/{step_id}/cancel | `{request_id}`; 202 `{request_id,command_id,status:"REQUESTED"}` after BE durable acceptance; does not assert robot publication or termination |
| GET /api/v1/media?workflow_id=...&step_id=...&cursor=... | Paginated gallery `{items,next_cursor}`; cursor is opaque, null means end |
| GET /api/v1/media/{asset_id} | Authorized mediaAsset metadata and currently valid URLs |
| GET /api/v1/media/{asset_id}/{original,thumbnail,poster,playback} | Authorized binary routes; missing derivative is not substituted with a robot path |
| GET /api/v1/camera/live/status | liveStatus with freshness and nullable viewer_url |
| GET /api/v1/camera/live | Authorized HTTPS multipart/x-mixed-replace relay; only if enabled/reachable |

Same-origin cookie authentication is proposed; mutating operations need BE session
authorization, CSRF defenses and durable application request_id deduplication.
FE cancel retry reuses request_id. BE maps it to one cancel command and enforces
Gateway's one-cancel-attempt rule. Product workflow-start/dispatch API already belongs
to Backend Workflow Executor; this kit does not invent a second executor or task API.

BE chooses existing SSE/WSS application transport. Proposed event shape:
schema_version=1, event_id, type, occurred_at, resource_id; types robot.status_changed,
workflow.step_updated, media.available, media.processing_failed, media.deleted,
camera.status_changed. Events invalidate/refetch the corresponding authorized GET.
For workflow.step_updated, resource_id is the qualified `workflow_id/step_id` pair
in these examples; agree escaping/routing with BE rather than treating a step ID
alone as globally unique.
BE must define subscription route/replay policy before FE implementation; event
transport is not the robot hsmibot.gateway.v1 socket. Dedup event_id, tolerate
duplicates/out-of-order hints, refetch on reconnect and periodically when necessary.

Error responses proposed `{code,message,retryable}`; HTTP status remains authoritative.
401 -> reauthenticate, 403 -> no access, 404 -> missing, 410 -> deleted/expired asset
per agreed policy, 409 -> operation conflict, 429/503 -> bounded retry. Do not display
raw robot/server errors or log URLs containing signed credentials.

## Workflow execution UI

Render transport delivery_state and execution_status independently. RECEIVED and
PUBLISHED mean delivery evidence, never running/success. RESULT_OBSERVED requires
the original terminal result status to determine SUCCEEDED/FAILED/CANCELED.
Backend may have PENDING/RUNNING business state, but Gateway publishes only results
it actually observes; do not infer a progress stream from its ability to parse
those status values. Missing/late evidence remains UNKNOWN or stale.

Show DELIVERY_UNCERTAIN prominently with reconciliation required, disable ordinary
retry/next-step controls and route to an authorized operator. Do not relabel it
FAILED merely to enable retry. Do not automatically rerun an action on browser
refresh/reconnect. Display controlled failure details from BE's authorized projection.

Keep cancellation REQUESTED/ACKNOWLEDGED/REJECTED/UNCERTAIN separate from execution.
Acknowledged cancellation is not CANCELED. Continue showing running/unknown until
terminal StepResult arrives. Unsupported cancel must explain that the robot action
may continue. Closing a panel or losing WSS does not stop physical execution.

## Robot connection and zone

Render ONLINE/OFFLINE/DEGRADED/UNKNOWN with last_seen_at from BE's heartbeat lease.
Browser connectivity and robot connectivity are separate indicators. commands_ready
does not prove Agent readiness; current contract reports agent_readiness=UNKNOWN.
Use that distinction in disabled controls/help text. Do not show "robot safe/idle"
based solely on a connected socket.

Show current zone and observation timestamp; nullable zone means unknown/unassigned.
After reconnect, cached zone can be old. Use BE stale policy and show age/unknown
rather than animating historical coordinates as current position. Optional M5
maps/pose/path/editor requirements are in [frontend-map-integration.md](frontend-map-integration.md);
the M4 application projections in this guide remain unchanged.

## Gallery, images and video

Successful CAPTURE_MEDIA attaches source media_id to the step; BE links an asset
when the original upload commits. Upload can arrive before or after WSS result.
Display capture success separately from original storage and processing. Before
asset arrival show "awaiting media confirmation"; the current robot does not report
upload queue/percent/failure over WSS. Do not promise a robot upload progress bar.

STORED/PROCESSING -> placeholder and poll/refetch as agreed; READY -> image/video;
FAILED -> derivative-processing error with authorized original access if available.
A processing failure does not make robot capture fail. Use stable asset IDs as UI
keys, cursor pagination, lazy thumbnails, image alt text and keyboard controls.

Use native video controls, poster and BE-provided browser-compatible playback URL.
Original mp4v can be unsupported: offer authorized download, do not assume it plays
everywhere. Verify seeking/HTTP Range and mobile/browser support. Refetch metadata
on expired signed URLs; cap retries, preserve playback position where feasible.
Handle deleted assets, 401/403, failed decoding and missing derivatives explicitly.
Never persist signed URLs as workflow evidence; persist asset ID and refetch them.

## Live camera panel

Fetch live/status first. NOT_CONFIGURED/UNAVAILABLE/STARTING/LIVE/STALE are proposed
BE states, not robot messages. LIVE requires BE fresh-frame evidence and permission.
Use viewer_url only when provided; an HTTPS same-origin session-authenticated
`<img>` MJPEG view avoids bearer tokens in a query string. Set appropriate CSP,
no-store/no-cache and disable proxy buffering on BE. Apply reconnect backoff and
stop viewing when panel closes to release viewer resources.

Offline/stale source -> visible timestamp/status and retry affordance; do not leave
the last image labeled live indefinitely. No direct HTTP robot URL in an HTTPS page.
Opening the panel does not automatically execute CAPTURE_MEDIA/STREAM: any start
intent goes through the existing BE workflow/authorization model. No camera start,
stop or stream relay is implemented by this documentation.
