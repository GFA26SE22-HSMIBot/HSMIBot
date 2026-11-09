# Mission capture media — 2026-10-29

The FULL Gateway accepts `EXECUTE_ACTION/CAPTURE_MEDIA` with a Backend-reserved numeric
`media_id`. SNAPSHOT captures a fresh JPEG; VIDEO records 1–15 seconds. The effects agent
uploads the file to `POST /api/gateway/robots/{robotId}/media/{mediaId}/upload` as multipart
part `file`, authenticated by `X-Robot-Gateway-Key`. Only the matching Backend response
`data.id` and `data.uploadStatus=AVAILABLE` permits a successful MQTT result. No local path,
storage URL or credential is published in MQTT.

## Configuration

Use [media-upload.env.example](media-upload.env.example) as a template for a private environment
file outside Git. `HSMIBOT_MEDIA_UPLOAD_URL` is the Backend origin, without a path, query,
userinfo or fragment. HTTPS is supported; HTTP is accepted only for Tailscale addresses/names
or loopback. Requests bypass HTTP proxy environment variables and refuse redirects so the
shared credential stays at the configured Backend. Ordinary HTTP over the public internet
is rejected.

`HSMIBOT_MEDIA_ROBOT_ID` must equal BE `MQTT_ROBOT_DATABASE_ID`, not MQTT wire ID `hsmibot`.
`HSMIBOT_ROBOT_GATEWAY_KEY_FILE` contains BE `ROBOT_GATEWAY_SHARED_SECRET` and must be readable
inside the container. Alternatively supply `HSMIBOT_ROBOT_GATEWAY_KEY` privately. This is
neither the MQTT password nor a Supabase service-role key. Supabase configuration and its
private bucket remain Backend-only.

Load those variables into the existing effects process environment before launching
`ros2 run robot_agent robot_agent_effects`. This document does not start services or replace
the existing FULL bring-up procedure. Missing upload configuration rejects capture before
touching the camera; other effects remain available. The camera subscription uses
`/aurora/rgb/image_raw`; ROS `sensor_msgs`, `cv_bridge` and OpenCV must be installed.

## Live camera stream (Backend relay)

Separate from Missions and MQTT. When `HSMIBOT_STREAM_HOST` (the Pi Tailscale IPv4) is set in the effects
process environment, `robot_agent_effects` opens the existing `MjpegStreamServer` at startup on
`http://<host>:${HSMIBOT_STREAM_PORT:-8081}/stream`, reusing its single camera subscription. Unset means off;
a bind/config error is logged and other effects keep working. The listener publishes no ROS topic, so the
FULL Gateway's effects admission is unchanged. Only the Backend VPS should reach it (Tailscale ACL); browsers
use the Backend relay. See BE-HSMIBot `docs/camera-live-stream.md`.

Both endpoints are authenticated:

| | |
|---|---|
| `GET /stream` | MJPEG, `multipart/x-mixed-replace; boundary=frame`, each part `image/jpeg` with `Content-Length` |
| `GET /health` | `200` with body `ok` |
| Required header | `X-Robot-Camera-Key: <shared secret>`, compared in constant time |
| Missing or wrong key | `401`, with no hint of the expected value; the secret is never logged |
| Any other path | `404` |

The secret comes from `HSMIBOT_STREAM_KEY`, or from the private file named by
`HSMIBOT_STREAM_KEY_FILE`, and must be at least 16 characters — the same value as the Backend's
`ROBOT_CAMERA_SHARED_SECRET`. Streaming fails closed: with `HSMIBOT_STREAM_HOST` set but the secret
missing, unreadable or too short, no listener opens at all. CAPTURE_MEDIA, ANALYZE_VISION and Mission
execution are unaffected either way, and a viewer connecting or disconnecting never touches a Mission.

## Completion and failures

- File limit: 26,214,400 bytes. Uploads retry at most three times on connection/timeouts,
  HTTP 429 or 500/502/503/504, always with the same file and media ID; backoffs are 1 and 2 s.
  Socket timeout is at most 10 s for snapshots, 20 s for video. Gateway/BE execution bounds
  are 45 s and requested video duration + 75 s, with a further 15 s BE transit allowance.
- VIDEO prefers H.264 (`avc1`/MP4), then VP8 (`VP80`/WebM). Missing both codecs fails with
  a clear error. It never substitutes MPEG-4 Part 2 (`mp4v`), which browsers cannot play.
  Camera frames above 15 FPS are dropped to preserve the requested playback duration.
- Camera, encoder and upload failures fail the step. The temporary file is removed after
  either upload success or failure; retry does not recapture. Backend Storage writes are
  serialized by media ID and a retry after AVAILABLE does not overwrite the object.
- CANCEL retains the existing effect semantics: it cannot interrupt an in-flight camera or
  HTTP operation. Its late result is ignored by the Gateway, while a completed upload may
  remain attached to the cancelled Mission. No STREAM action is admitted by this node.
- The Backend validates result ID, mode, MIME, byte size, step association and stored
  AVAILABLE status before completing the Mission. Clients use the authenticated media
  listing/download APIs; House MEDIA policy applies to private file access.

Offline HTTP, encoder-boundary and Gateway tests are not camera/hardware or live Supabase
acceptance. Verify both JPEG and a browser-playable short video in the reviewed deployment.

## Recorded verification

On 2026-10-29, 290 portable tests and 302 subtests passed: the MQTT Gateway suite plus
`test_capture_camera.py`, `test_capture_media_upload.py`, and the existing execute-action,
video and stream suites. NumPy/OpenCV and other test dependencies were installed only in
an isolated `/private/tmp` venv. Temporary paths used `TMPDIR=/private/tmp` so the durable
journal's canonical-directory checks remain strict on macOS.

The initial full run also exposed six unchanged Linux lifecycle tests that cannot pass on
macOS (`/proc` and `os.pidfd_open` are absent). The passing portable run explicitly deselected
these methods, without changing their code or weakening production checks:

- `test_c8.py::C8Tests::test_agent_down_signals_only_verified_pidfd_and_status_never_signals`
- `test_c8.py::C8Tests::test_agent_duplicate_lock_precedes_ros_init_and_sigterm_closes_worker`
- `test_c8_observation.py::ObservationTests::test_gateway_snapshot_lifecycle_and_cleanup_preserve_original_failure`
- `test_c8_observation.py::ObservationTests::test_owned_exit_observation_waits_for_same_pidfd_without_signaling`
- `test_c8_observation.py::ObservationTests::test_owner_change_missing_pidfd_poll_error_and_timeout_never_prove_exit`
- `test_c8_observation.py::ObservationTests::test_ready_snapshot_binds_freshness_process_scope_and_instance`

Run those six on Linux before treating the historical lifecycle suite as fully verified.
The three Backend/Robot MQTT v2 schema copies were compared byte-for-byte successfully.
