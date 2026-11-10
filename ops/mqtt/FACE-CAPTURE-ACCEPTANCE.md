# Stationary face-trigger capture acceptance

This opt-in runner reads the existing `/aurora/rgb/image_raw` ROS stream. It does
not activate navigation, publish motion, or complete a Mission/Step.

## Flow

1. Send a fresh JPEG to the Pi-local AI service at `127.0.0.1:8100`.
2. Require a face detection score of at least 0.65 on two consecutive samples.
3. Commit a new request UUID to SQLite before writing an immutable JPEG to SSD.
4. Preserve the exact JPEG analyzed by AI: fsync, atomic rename, SHA-256 manifest.
5. Register the same UUID with the Backend Robot Capture API and claim its Media ID.
6. Report `LOCAL_READY`, upload, and require matching ID, MIME, size, SHA-256 and
   `AVAILABLE` in the Backend upload response.

Registration or upload retry always uses the same UUID and local object. A
restart never takes another photograph for an existing event. A missing file
after intent becomes `UNCERTAIN` and blocks further captures for review.

Another encounter requires five consecutive samples without a face, a 60-second
cooldown, and completion of all previous uploads. Startup with existing events
requires observing absence again. AI/network errors do not count as absence.

## Configuration

Private JSON, mode `0600`, containing:

```json
{
  "backend_url": "http://<VPS-tailnet-address>:8080",
  "robot_id": 9,
  "gateway_key": "<provisioned Backend Gateway credential>",
  "ai_token": "<Pi-local AI SERVICE_TOKEN>"
}
```

Keep this file outside tracked source. On the acceptance Pi it is inside the
ignored media directory. Never print or commit credentials.

The existing ROS container must use host networking for the loopback AI endpoint.
The media directory must be on the verified SSD bind mount, with a private root
and a single storage owner. Do not reuse the independent capture worker's root.

## Bounded test on the Pi

The existing camera publisher and local AI container must already be running.
From the ROS container, after sourcing ROS:

```bash
export PYTHONPATH=/home/ubuntu/ros2_ws/src/robot_agent:${PYTHONPATH:-}
python3 -u -m robot_agent.media.face_capture_node \
  --config /home/ubuntu/ros2_ws/media/face-trigger-config.json \
  --root /home/ubuntu/ros2_ws/media/face-trigger-acceptance-20261110 \
  --ssd-mount /home/ubuntu/ros2_ws \
  --seconds 180 --max-captures 1
```

The initial acceptance is limited to one capture, then exits after confirmed
upload. Exit 2 means the target was not completed within the observation window;
it does not mean an absent person was detected. A later invocation with the same
root resumes pending work. An already completed one-capture run exits without
creating another object. Bounds are 1..3600 seconds and 1..10 captures per run.

The runner retains the Pi file. It does not perform local retention, delete VPS
objects, identify people, or install an unattended boot service.

## Regression

On Pi Linux, 2026-11-10: `test_face_trigger_capture.py`,
`test_independent_capture.py`, and `test_independent_capture_http.py`:
**56 passed, 0 failed, 0 errors, 0 skipped**.

These tests cover no-face gating, dedupe, exact JPEG preservation, registration
response loss, upload retry, restart after rename, missing-file uncertainty,
absence/cooldown rearming and low-space refusal. Physical camera-to-VPS evidence
must be recorded separately from this automated result.

Physical observation on 2026-11-10: the bounded 180-second run analyzed 147 live
camera frames, detected a face in 0 frames, reported 0 processing errors and
completed 0 uploads. It exited with code 2 (observation target not reached).
Backend authenticated preflight returned HTTP 200 for Robot 9. No Capture
Request or Media was created by this run. Positive live capture-to-VPS acceptance
remains pending a person appearing in the camera view. AI stayed healthy and the
three existing Robot containers were not restarted.

Positive live run on 2026-11-10, after the operator entered the camera view:

- Two consecutive analyzed frames contained faces; one immutable JPEG was saved.
- Request UUID: `ac8fb9cc-15a3-4388-9e69-ad6669297e83`.
- Robot 9, House 10, Media 41. Backend reports `LOCAL_READY` and `AVAILABLE`.
- JPEG size: 92,834 bytes.
- SHA-256: `982151b6621339ddb29448514d9a6a14674af99a9db98bca3256ca7144ad57fd`.
- Upload completed on attempt 3, retaining the original Media ID and bytes.
- Re-registering the same UUID returned the same Media ID and confirmed metadata.
- The actual VPS canonical file was read and hashed independently; it matches
  the Pi SSD file in size and checksum.
- VPS file: `/var/lib/hsmibot/media/objects/media/house-10/robot-9/media-41/original`.
- Run exited 0 after one completed capture. No unattended capture loop remains.

This proves live detection-triggered JPEG preservation and VPS storage. It does
not measure recognition accuracy or constitute a quota/concurrency load test.
