# Probe Aurora 930 frame modes (no production bump without bench)

Aurora publish size drives MJPEG size 1:1 (no stream-side resize). Current lab/prod
acceptance uses `resolution_mode_index=2` → **640×400**.

## Probe

On the robot (with Aurora driver available):

```bash
# Inspect launch default
grep -n resolution_mode_index \
  ~/Documents/SEP490/HSMIBot/deptrum_ws/src/deptrum-ros-driver/launch_aurora930/launch/aurora930_launch.py

# After driver is up, confirm streamed size via MJPEG health (requires stream key):
curl -sS -H "X-Robot-Camera-Key: $HSMIBOT_STREAM_KEY" \
  "http://${HSMIBOT_STREAM_HOST}:8081/health"
# Expect: {"status":"ok","frameWidth":640,"frameHeight":400,"jpegQuality":85}
```

To list SDK modes, use the Deptrum Aurora sample / `GetSupportedFrameMode()` from the
vendor SDK and log each mode’s RGB WxH. Prefer a mode ≥ current only after:

1. Stream FPS stays ≥ 10 under Tailscale load
2. Face + fire CPU on VPS remain within budget (see AI fire native bench)
3. Navigation/teleop latency unchanged

## Policy

- Do **not** change `resolution_mode_index` in production until the above bench passes.
- JPEG quality stays `HSMIBOT_STREAM_JPEG_QUALITY=85` unless separately tuned.
