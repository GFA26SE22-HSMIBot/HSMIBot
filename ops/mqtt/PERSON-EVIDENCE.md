# Person-triggered evidence capture (FACE-04) — 2026-10-31

Offline implementation only: the Robot is OFF and nothing here was run on the Pi, Gateway, ROS or camera.

## What the Robot does

`SENSE_AND_DETECT / ANALYZE_VISION`, `mode: PERSON_DETECTION`, with the Backend-reserved `on_detect`:

```json
{"mode": "PERSON_DETECTION", "timeout_seconds": 15, "min_confidence": 0.5,
 "on_detect": {"capture_mode": "BEST_SHOT", "duration_seconds": 4, "max_images": 3, "media_ids": [101, 102, 103]}}
```

1. The effects agent starts the SCRFD face detector (model load overlaps the wait) and watches
   `/robot_agent/vision/person_detections` (YOLO26n NCNN, unchanged Vision Worker) for up to `timeout_seconds`.
2. No person above `min_confidence`: success with `detected:false`, `evidence:null`; nothing captured or uploaded.
3. Person: sample fresh camera frames from the existing `RosCameraAdapter` subscription (no new camera open, MJPEG
   live view untouched) at ≤ `HSMIBOT_EVIDENCE_FPS` for `duration_seconds`. Each JPEG goes to
   `infer_face_server.py --quality` (SCRFD boxes, landmarks, capture quality only: no embedding, gallery or identity).
4. Ranking: usable face > any detected face (side view kept) > person without visible face (back turned), then quality
   score (size, sharpness, pose, light, confidence). Kept frames are ≥ `HSMIBOT_EVIDENCE_MIN_GAP_SECONDS` apart. If any
   face frame exists only face frames are uploaded; otherwise the single best person frame (`NO_USABLE_FACE`).
5. Memory: at most `max_images` JPEGs plus the frame being scored. Full camera frames are uploaded, never 112×112 crops.
6. Upload: existing `POST /api/gateway/robots/{id}/media/{mediaId}/upload` (same `HSMIBOT_MEDIA_UPLOAD_URL`, robot ID,
   gateway key as CAPTURE_MEDIA), one shared deadline `HSMIBOT_EVIDENCE_UPLOAD_SECONDS`; temp files are deleted.
7. Result (compacted by the Gateway, ≤ 4096-byte envelope):

```json
{"action": "ANALYZE_VISION", "mode": "PERSON_DETECTION", "detected": true, "count": 1, "max_confidence": 0.88,
 "recognition_status": null, "person_id": null, "unknown_person": null,
 "evidence": {"capture_mode": "BEST_SHOT", "face_status": "USABLE_FACE", "frames": 12,
              "media": [{"media_id": 102, "size_bytes": 51234, "face_count": 1, "face_score": 0.86}]}}
```

Camera timeout, no usable person frame, upload failure or cancel → FAILED (`EVIDENCE_CAPTURE_CANCELED`,
`MEDIA_UPLOAD_*`, …). A failed face detector does not stop capture: `face_status: NOT_ASSESSED`.

## Bounds, cancel, duplicates

- Gateway budget: `timeout_seconds + 2 + duration_seconds + 40`; the Backend sends a matching expiry.
- A Backend CANCEL or Gateway execution timeout publishes `/full/effect_cancel` (`{workflow_id, step_id}`); the
  effects agent subscribes only (admission unchanged) and stops sampling and any upload not yet started.
- One capture session at a time (`EVIDENCE_CAPTURE_BUSY`). A duplicate MQTT command replays the journaled result;
  the agent pipeline never re-executes a completed step ID.

## Configuration (effects agent environment)

| Variable | Default | Bounds |
| --- | --- | --- |
| `HSMIBOT_EVIDENCE_FPS` | 3 | 0.5..5 |
| `HSMIBOT_EVIDENCE_MIN_GAP_SECONDS` | 0.5 | 0..5 |
| `HSMIBOT_EVIDENCE_UPLOAD_SECONDS` | 30 | 5..30 |
| `HSMIBOT_EVIDENCE_FACE_INPUT_SIZE` | 640 | 320 or 640 (640 helps faces at 2–2.5 m) |
| `HSMIBOT_EVIDENCE_MIN_FACE_PX` | 24 | usable-face size on the Robot |
| `HSMIBOT_VISION_PYTHON`, `HSMIBOT_FACE_SERVER_SCRIPT`, `HSMIBOT_FACE_MODEL` | Pi paths under `/home/ubuntu/ros2_ws/vision` | |

## Not verified

- Pi 5 CPU/RAM with YOLO (3 fps) + SCRFD-640 (≤ 3 fps) + MJPEG at once; real per-frame latency.
- Face detection at 2–2.5 m and from the low, upward-looking camera; no clear face means recognition cannot be assured.
- Thresholds (`min_face_px`, sharpness) are uncalibrated.
- Deploy Robot (effects agent, Gateway, schema) together with the Backend: an older Gateway rejects `on_detect`.
