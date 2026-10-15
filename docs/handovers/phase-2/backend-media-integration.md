# Backend implementation guide — JPEG/MP4 and live source

Status: current Gateway upload behavior CONFIRMED; BE API/storage/FE access
**PROPOSED**, unverified against an actual BE. Read [media contract](media-contract.md)
and [complete fixtures](examples/media.json). Fixture hashes, sizes and idempotency
keys are calculated from existing source-encoded synthetic bytes, not real captures.

## Upload wire requirements

Proposed `POST /api/v1/robot/media`; actual HTTPS URL must be confirmed. Gateway
sends Authorization: Bearer from a private file, Idempotency-Key and Content-Length.
Content-Type is multipart/form-data with a generated boundary; exactly these parts:

| Part | Content type / content |
|---|---|
| metadata | application/json; complete JSON shown in examples/media.json |
| file | image/jpeg named capture.jpg OR video/mp4 named capture.mp4; binary bytes |

The HTTP body is multipart, **not a JSON object containing base64**. The examples
file describes its metadata/receipt and headers, not a replacement wire format.
Do not require an extra media ID URL parameter, presigned handshake, chunked upload
protocol, separate completion request, or redirect: the current uploader does none.
TLS certificate/hostname checks are mandatory. Robot credentials are not FE tokens.

Metadata required fields: schema_version=1, robot_id, workflow_id, step_id, media_id,
mode, capture, sha256, size_bytes, mime_type. Capture is normalized supported Agent
metadata: dimensions/topic/media_id/size/encoding and VIDEO container, frames, fps,
duration_seconds, optional requested_duration_seconds. It excludes file_path.
Nested action/mode remain in the original StepResult but are not added to capture
in upload metadata. STREAM has no upload metadata or binary file.

JPEG encoding is jpeg; VIDEO encoding is mp4v and container mp4. Requested duration
is <=60 s; Gateway allows actual encoded duration <=72 s for encoder tolerance.
Do not incorrectly reject a valid upload by treating actual duration as a strict
60 s ceiling. Minimum accepted VIDEO frames is two. BE must independently validate
actual bytes, size/checksum/type and bounded decoder properties; a signature is not
full media validation. Default original limit is 268,435,456 bytes; provision HTTP
body limits **above** that value for multipart/metadata overhead, or agree a smaller
robot max_file_bytes. Do not buffer a maximum-sized video in server memory.

Idempotency key is SHA-256 of UTF-8 compact JSON of:

```text
["v1", robot_id, workflow_id, step_id, media_id, mode]
```

Use commas/colons without spaces and Python-compatible ensure_ascii=true escapes;
non-ASCII escaping/case matters. The key excludes checksum and transport message ID.
Use test vectors in examples/media.json, including a non-ASCII identity vector.
Prefer preserving the robot's supplied key plus verifying the exact algorithm;
do not hash a differently serialized object or reuse WSS event IDs as upload keys.

## Atomic storage and duplicate handling

1. Authenticate/scope request to the single robot. Authorize the execution
   association without assuming upload and WSS result arrive in either order.
2. Reserve/serialize a unique `(authenticated_robot_id,idempotency_key)` record.
   Stream binary to private temporary storage, calculate bytes/hash, validate
   metadata and verify supplied key/checksum/size. Enforce body/time/rate limits.
3. For an existing completed identical request return 200 with the **same original
   receipt/asset identity**. Different checksum/content for a used key returns 409.
   Validate normalized metadata too; do not silently change association on replay.
4. Finalize durable original storage and DB identity/metadata before returning 201.
   Object storage + SQL are usually not one transaction: implement a recoverable
   staging/finalization state machine, orphan cleanup and repair for each crash
   boundary. A row referencing a nonexistent object cannot count as committed.
5. Concurrent same-key uploads must converge on one asset. Wait safely or use
   retryable 429/503 while one is pending; never return an empty 202/204 receipt.
6. After commit enqueue derivative processing and application notification through
   a durable job/outbox mechanism. Resume processing after BE restart.

Successful body <=16 KiB, JSON, with exactly the meaningful receipt fields:
backend_media_id (nonempty string <=512 chars), source_media_id (matching media_id),
sha256 (matching bytes), processing_status STORED/PROCESSING/READY/FAILED. 201 new,
200 duplicate. Gateway keeps only those four fields and does not consume asset URLs
or poll status from the receipt. Additional response fields cannot change its state.
Original storage success with derivative FAILED is still Gateway UPLOADED.

| HTTP / failure | Current Gateway action | BE implication |
|---|---|---|
| 200/201 + valid receipt | UPLOADED | Original must be durable |
| 408, 429, 5xx, transport failure | Retry within six total attempts | Same key/body; optional bounded Retry-After used |
| Malformed/mismatching JSON receipt | Retryable invalid_receipt | Lost response/receipt cannot create second asset |
| Receipt >16 KiB | Permanent response_too_large | Keep response small |
| 401/403, 409, 413/415/422, other non-success, redirects | FAILED, no automatic replay | Repair/reconciliation; explicit operator retry only within remaining budget |
| Missing/unsafe/replaced local file | RECONCILIATION_REQUIRED | No guessed association or forced checksum reset |

Defaults: six attempts, jittered exponential 2..300 s cap, 5 s connect, 15 s I/O,
120 s total transfer timer; OS DNS limits still apply. Retry-After is bounded by
backoff_cap. Do not require error body JSON for Gateway interoperability; it uses
HTTP status and Retry-After, and does not log server bodies. Auth-token rotation is
read on each new attempt but does not automatically revive a permanently failed job.

## BE asset model and secure application access — PROPOSED

Persist asset ID, authenticated robot identity, source execution/media IDs, key,
checksum/size, mode, original encoding/container/dimensions/duration/fps/frames,
receipt time, storage location, processing status, derivatives, failure category,
retention/deletion and access scope. Capture time is unknown unless independently
established; do not relabel Gateway observation time as camera time.

Keep original binaries private. Use bounded sandboxed JPEG thumbnail and video
poster/transcoding jobs; retain original mp4v and generate browser-compatible
MP4/H.264/fast-start when required by the supported browsers. Check licenses and
product codec choices with the deployment owner. Never pass arbitrary input to a
privileged decoder or trust file extensions. No robot-side transcoder was added.

BE owns STORED -> PROCESSING -> READY or FAILED projection and explicit retry
operations for processing. FE uses BE status; local Gateway PENDING/RETRY_WAIT/FAILED
are not WSS events or an implemented query API. Before upload is observed, report
UNKNOWN/awaiting original rather than inventing an upload failure/percentage.
Do not use lack of a file row to overwrite successful robot capture evidence.

Proposed application endpoints/examples are in [FE guide](frontend-integration.md).
Authorize every metadata/binary request; use same-origin session URLs or short-lived
signed HTTPS URLs. Never expose private bucket keys, robot file_path or credentials.
Implement HTTP Range (206 and valid Content-Range), accurate MIME/length, expiration
refresh, 401/403/404/410 handling, privacy/cache policy, CORS if cross-origin, and
deletion of original/derivatives with retained replay protection. Align idempotency
retention with robot retry/operator lifetime; no fixed safe expiry is confirmed.

## STREAM / live camera boundary

The existing Agent starts MJPEG when CAPTURE_MEDIA/STREAM executes. Its tailnet
HTTP server and port (usually 8081) remain unchanged. File queue excludes STREAM.
Media stores its announcement as DEFERRED. Realtime, when enabled, forwards the
original STREAM StepResult with stream_url/protocol/dimensions/topic and no media_id.
BE can derive a candidate source from that result; the proposed historical
`PUT /api/v1/robot/live-source` is **not called by current Gateway**.

Do not trust a client-supplied URL. BE must use an approved exact robot tailnet
IPv4/port/path allowlist with ACLs, no redirects, bounded upstream/viewer resources,
shared upstream/fanout, slow-viewer dropping and fresh-frame detection. The robot
listener has no application auth; tailnet ACL controls are necessary. A stored
STREAM result or `/health` response does not prove fresh frames.

If BE tailnet access is confirmed, implement authorized same-origin HTTPS MJPEG
relay for FE. If unreachable, mark live camera unavailable until a separately
approved tunnel/WebRTC design exists. M4 control WSS carries neither MP4/JPEG bytes
nor MJPEG frames. Do not expose a public robot listener or route FE directly to
ROS/tailnet to bypass this integration decision.
