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

## Local enrollment embeddings

Add `--embeddings` to the runner above and provide `ai_token` in its private
config to generate embeddings through the Pi's authenticated loopback AI service
at `127.0.0.1:8100`. This does not activate a FULL subsystem or recognition worker.
For a rebuild without any VPS contact, replace `--embeddings` with
`--local-embeddings-only --house-id 10` (use the expected House ID). This requires
an already verified SSD gallery for that House; it cannot create enrollment data.

The client requires loaded SCRFD 10G KPS (`scrfd_10g_kps`) and ArcFace R100
(`arcface_r100`). It accepts exactly one detected face with score >= 0.65,
passed AI quality checks and a finite, normalized 512-dimensional float32 vector.
Images with no usable face or multiple faces fail the build; no partial gallery
is published. JPEG and PNG originals retain their original MIME and bytes.

Derived private files live in `generations/{galleryVersion}/embeddings-{modelFingerprint}.json`.
Each entry retains image ID, member/profile IDs and source SHA-256. Atomic
publication fsyncs the containing generation directory. Gallery removal also
removes its derived cache. No embeddings are uploaded to the VPS or logged.

Use `FaceGalleryEmbeddings(store, LocalEmbeddingAi(token)).read(expected_house_id)`
as a context manager while consuming embeddings. It verifies the original photos
and House scope before returning cached vectors, and checks the loaded model on
every read. Do not retain biometric results outside this context. Matching a probe
must also require its model fingerprint to equal the gallery fingerprint; local
identity matching is not implemented by this change.

A changed fingerprint rebuilds every embedding from verified original photos on
SSD, even without Internet. The source gallery version remains unchanged. The
client checks model identity on each inference and again before publication;
model replacement or inference failure cannot fall back to an old model cache.
Existing generations remain available for retry, but vectors from an old model
are never selected for the current model. AI service availability is still needed
to verify which weights are loaded; Internet access is not.

## Verification

Pi Linux/ext4, 2026-11-10: gallery + face-trigger + independent capture/HTTP:
**77 passed, 0 failures, 0 errors, 0 skipped**. The gallery-specific subset has
21 tests. HTTP tests use synthetic registration bytes and a loopback server;
they do not transfer real household enrollment images from production.

Local embedding checkpoint, Pi ARM64/Linux, 2026-11-10: **125 passed** across
gallery, embeddings, face-trigger, independent capture/HTTP and stationary ops
regression (23 embedding tests). Covered model replacement, original-image
replacement, offline rebuild, wrong House, revocation, corrupt vectors/originals,
interrupted publication and invalid/multiple-face AI responses.

The AI service subset passed **10 tests**. A separate isolated container loaded
the actual SSD weights and extracted normalized 512-D vectors from the existing
capture acceptance JPEG, with fingerprint
`2ca95e2bee2c3f088509c6db52481730596c6713f79c944afd28f6b05605c345`.
That photograph contains multiple detected faces and is correctly rejected for
enrollment. It was not added to any member/profile. These checks do not prove
real household enrollment or identity matching. Production AI and FULL activation
were unchanged; the updated code was tested from a separate source snapshot.
