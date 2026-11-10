# Local Face AI in FULL

`robot-up` can supervise the already-installed Pi AI container. It does not build
images, pull releases, download models or start capture/gallery workers. Existing
navigation and attended START approval remain unchanged.

## Enable once on the Pi

Install private `/etc/hsmibot-full/face-ai.json` readable by the operator (0600):

```json
{
  "container": "hsmibot-face-ai-face-ai-1",
  "token_file": "/home/hsmibot/GFA26SE22-HSMIBot/ros2_ws/media/face-trigger-config.json",
  "model_root": "/home/hsmibot/AI-service-HSMIBot/models",
  "storage_fs_uuid": "8abab6b9-ef90-4fee-ae3d-91079bfae7c1"
}
```

These paths/UUID describe this Pi's NVMe deployment; use the actual filesystem
UUID on other hosts. The token file is private JSON containing `ai_token`; no
token is placed in command arguments, logs, source or the FULL session record.
The AI service must already expose port 8100 on host loopback, with its configured
token matching that client file. Its `/app/models` mount must be a read-only bind
of `model_root`, containing the two ONNX files in `antelopev2/`.

Without this config, AI integration remains disabled for compatibility with other
Robot installations. An existing malformed/unreadable config blocks startup.

## Lifecycle

1. Read-only preflight checks the existing container, private credential file,
   model files, filesystem UUID and model bind. Missing SSD refuses startup.
2. The session records container ID and whether it was initially stopped before
   starting it by ID. A running AI service is reused without restart.
3. Wait up to 180 seconds, polling `/ready` and authenticated
   `/internal/v1/models`. Require loaded SCRFD 10G KPS + ArcFace R100, expected
   filenames and a SHA-256 fingerprint. Never follow redirects or use proxies.
4. Start the normal ROS/FULL path only after AI readiness. Startup failure rolls
   back only resources the session started. No `--approve-live` is implied.
5. `robot-status` reports AI readiness/model/auth health, including when FULL is
   stopped. It is read-only. An AI outage in a running session reports degraded
   capability; this CLI does not introduce an automatic process-restart loop.
6. `robot-down` stops Gateway/telemetry and the ROS launch/owned ROS container
   before stopping an AI container that the session started. It leaves a service
   that was already running alone, and never stops a replacement container ID.
   Failed consumer shutdown retains the session and leaves AI available for retry.

Docker's existing `unless-stopped` policy still controls daemon/reboot behavior;
an AI service Docker already restarted is treated as preexisting. Use
`robot-down` before stopping or replacing AI manually. No permanent changes to
capture flags, gallery polling, motion authority, maps or model weights occur.

For standalone image/model deployment see
[Pi AI deployment](../../../AI-service-HSMIBot/PI-LOCAL-DEPLOYMENT.md).

## Regression checkpoint

2026-11-10: Linux/WSL canonical Git snapshot with the new source overlaid:
**286 passed, 121 subtests passed, 0 failures/errors/skips**. This combines FULL
session/bringup/map/navigation tests, AI lifecycle tests, gallery/embedding tests,
independent capture/HTTP, face-trigger and stationary diagnostics. The AI subset
covers owned/preexisting containers, replacement IDs, readiness timeout,
interruption, downstream failure rollback, read-only status, SSD/model-bind
preflight, authentication and model-response validation.

Live deployment/`robot-up` acceptance is pending: Pi Tailscale SSH timed out from
both the workstation and VPS during this checkpoint. No AI config or source was
installed on the Pi by this change; existing runtime state was not modified.
