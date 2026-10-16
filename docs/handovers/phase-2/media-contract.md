# Media v1 contracts

Status: existing ROS contract VERIFIED; new HTTPS/FE APIs PROPOSED.

The [Backend media implementation guide](backend-media-integration.md) specifies
durable storage/concurrency and secure FE access requirements. Complete exact
synthetic JPEG/MP4 metadata, receipts, keys and hashes are in
[examples/media.json](examples/media.json). Its documentation-only schema does not
change Gateway runtime validation. Application API examples remain PROPOSED.

## Existing input: unchanged

Topic `/robot_agent/step_result`, std_msgs/msg/String with JSON:

```json
{
  "workflow_id": "wf-test",
  "step_id": "step-test",
  "status": "SUCCEEDED",
  "output": {
    "action": "CAPTURE_MEDIA", "mode": "SNAPSHOT",
    "file_path": "/home/ubuntu/ros2_ws/media/sample.jpg", "media_id": "sample",
    "width": 32, "height": 32, "size_bytes": 647,
    "encoding": "jpeg", "topic": "/aurora/rgb/image_raw"
  },
  "error": null
}
```

This example uses the existing 647-byte synthetic JPEG fixture in
examples/media.json; real capture sizes vary. VIDEO additionally
contains encoding=mp4v, container=mp4, frames, fps, duration_seconds and optionally
requested_duration_seconds. STREAM instead contains stream_url/protocol/width/
height/topic; it has no file_path or media_id. Gateway does not add these fields
to the original result or fabricate a STREAM media_id.

Upload policy: when explicitly enabled, upload every validated successful
SNAPSHOT/VIDEO capture. storage_required is absent; it is not interpreted as an
upload permission flag. Existing Agent rejects storage_required=false for file
captures. Optional future Gateway-side request correlation may persist exact
workflow_id/step_id request metadata from an independently approved bridge or
Backend, but observing a volatile request topic alone cannot guarantee correlation.
No request subscription is implemented in Media v1.

Unknown actions and unsuccessful results are ignored. Malformed capture events
are rejected and counted; raw payloads are never logged. Oversized integers,
unpaired Unicode surrogates and duplicate JSON keys fail closed without terminating
the callback. Identifier length,
event size, finite positive numeric metadata, encodings, topic format and source
URL structure are validated. Unknown fields are not forwarded. Actual video
duration may differ slightly from requested duration; the parser accepts the
existing encoder tolerance and rejects requested durations above 60 seconds.

## PROPOSED upload

`POST /api/v1/robot/media` over authenticated HTTPS. Endpoint is supplied by
configuration; there is no shipped production hostname. `Authorization: Bearer`
credential is read from an owner-only file on each attempt, allowing rotation.
`Idempotency-Key` is lowercase SHA-256 hex of UTF-8 compact JSON using ASCII
escapes for this array (including literal JSON null where applicable):

```text
["v1", robot_id, workflow_id, step_id, media_id, mode]
```

Only file captures are uploaded. robot_id is one stable configured installation
identity, not a fleet registry. Do not change it between retries/restarts.

Multipart parts:

- metadata: application/json with schema_version=1, robot_id, workflow_id,
  step_id, media_id, mode, mime_type, size_bytes, sha256 and capture metadata.
- file: streamed bytes, image/jpeg or video/mp4. The transport filename is fixed
  capture.jpg/capture.mp4, independent of untrusted identifiers.

capture contains original supported dimensions, encoding, topic, size, media_id,
and VIDEO fields. Local absolute file_path is deliberately excluded from the
HTTPS metadata; the original ROS result is untouched. No capture timestamp is
invented; Backend records receipt time and the local journal records observation.

Accepted response, maximum 16 KiB:

```json
{
  "backend_media_id": "asset-snapshot",
  "source_media_id": "sample",
  "sha256": "f9dc49bbe7b9827b9da334080ef5284c92ab5bdcf126ef2ce2da9eb8e7bebd6b",
  "processing_status": "STORED"
}
```

201 means the original and its record are durably persisted. Identical replay
returns 200 with the same receipt. processing_status may be STORED, PROCESSING,
READY, or FAILED (derivative processing failure does not undo original storage).
Gateway UPLOADED means the original is acknowledged, not that playback is ready.

Backend requirements: atomically bind key to content checksum, validate claimed
checksum/size/type, return 409 on same-key different content, and retain
idempotency records for the replay lifecycle. Keys exclude checksum intentionally,
so replaced files cannot silently create a second asset under the same identity.

408/429/5xx and network failures are retryable within six attempts. 429 respects
bounded Retry-After. Other non-200/201 statuses, including redirects and 4xx, fail.
401/403 require credential repair plus explicit operator retry within the original
budget; no retry storm or automatic credential acquisition. Malformed JSON or
mismatching receipts are retryable with the same key. Responses above 16 KiB are
permanent response_too_large failures. Response bodies and Authorization are not logged.

## Gateway states

PENDING -> UPLOADING -> UPLOADED; transient error -> RETRY_WAIT -> UPLOADING.
Attempt exhaustion/permanent HTTP failure -> FAILED. Unsafe/missing/changed local
file -> RECONCILIATION_REQUIRED. STREAM is stored in a separate announcements
table, summarized as DEFERRED, and never inserted into the file-upload jobs table.

The same event does not reset a job or its attempt count. A same-key event with
different normalized metadata is rejected as conflicting_duplicate. Checksum is
pinned before first network attempt and must match on every retry.

Exactly-once delivery is not promised: at-least-once attempts plus Backend
idempotency produce one asset if the proposed Backend contract is honored.
