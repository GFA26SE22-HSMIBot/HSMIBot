# Household enrollment gallery on Pi SSD

The Backend owns enrollment images and ACTIVE profile/member scope. The Pi
downloads a complete versioned gallery through the authenticated Gateway API.
It never automatically enrolls people from surveillance captures.

Full API, filename rules, version algorithm and evidence:
[face gallery contract](../../../BE-HSMIBot/docs/integration/face-gallery-sync-v1.txt).

## Opt-in operation

Deploy the new Backend gallery endpoints before enabling this runner. No FULL
subsystem or boot service was enabled by this change.

Inside the ROS container after sourcing ROS:

```bash
export PYTHONPATH=/home/ubuntu/ros2_ws/src/robot_agent:${PYTHONPATH:-}
python3 -m robot_agent.media.face_gallery_node \
  --config /home/ubuntu/ros2_ws/media/face-trigger-config.json \
  --root /home/ubuntu/ros2_ws/vision/private/face-gallery \
  --ssd-mount /home/ubuntu/ros2_ws
```

Config is private JSON (0600): `backend_url`, `robot_id`, `gateway_key`. Existing
capture config can supply those keys. Use a distinct gallery root, never capture
storage. The SSD preflight rejects a missing mount and root-filesystem fallback.
The existing exclusive root lock prevents two cooperating sync processes.

Default is one attempt: exit 0 on success, 2 on failure. `--poll-seconds 30`
enables polling. The runner does not capture images or publish motion/StepResult.

## Recognition consumer

```python
with store.read(expected_house_id) as (manifest, image_paths):
    # Keep this context open while AI reads the files.
    # Do not retain paths after leaving the context.
    pass
```

Downloads use bounded streaming, checksum verification, fsync and atomic snapshot
publication. Network failure preserves the last complete gallery. Known
revocation/reassignment invalidates the old gallery; deletions wait for readers.
Offline revocation is learned only at the next successful Backend contact; no
cache lease/TTL is introduced here.

Embedding generation and local identity matching are the next phase. Cache those
embeddings by gallery version and model fingerprint; the image snapshot version
is independent of the current AI model.

## Verification

Pi Linux/ext4, 2026-11-10: gallery + face-trigger + independent capture/HTTP:
**77 passed, 0 failures, 0 errors, 0 skipped**. The gallery-specific subset has
21 tests. HTTP tests use synthetic registration bytes and a loopback server;
they do not transfer real household enrollment images from production.
