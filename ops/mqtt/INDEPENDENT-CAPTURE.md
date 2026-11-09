# Independent JPEG capture on Pi SSD

This opt-in worker is separate from Mission, `CAPTURE_MEDIA` workflow actions,
`STEP_RESULT`, FULL Gateway admission and Step timeout work. It changes no existing
Mission execution path. Backend V60 is not deployed by this change; live API
acceptance must wait for an explicitly approved staging/release.

Backend contract: [independent capture v1](../../../BE-HSMIBot/docs/integration/independent-capture-v1.txt).
Implementation: [media package](../../ros2_ws/src/robot_agent/robot_agent/media).

## Scope and state

One SNAPSHOT request UUID maps to one Backend Media ID and one immutable UUID.jpg.
The worker polls authenticated HTTP, claims with the stable token, captures a fresh
ROS JPEG and reports its actual byte size/SHA-256. It never emits a Step result.
VIDEO jobs are left unclaimed. Uploads retain the existing 25 MiB bound and
in-memory multipart implementation; large video and streaming are not implemented.

Three state axes are journaled independently:

| Axis | States |
| --- | --- |
| Capture/local | RECEIVED, CLAIMED, STARTED, LOCAL_READY, UNCERTAIN, FAILED, MISSING, DELETING, DELETED |
| AI | PENDING, RUNNING, RETRY, COMPLETED, FAILED_TERMINAL |
| Upload | PENDING, UPLOADING, RETRY, AVAILABLE, NOT_POSSIBLE |

AI success does not imply upload success. Upload success never unlinks the local
file. A failed network poll does not prevent processing previously journaled files.
The initial runner executes bounded work sequentially under one process owner;
these states are independent, but workers are not parallel threads or services.
A poll/HTTP timeout can delay the next AI pass; this is not a real-time scheduler.

## SSD and journal protocol

- Use one dedicated private directory on a genuinely mounted SSD filesystem.
  Startup rejects missing mounts, root-filesystem fallback and symlink paths.
  The runtime requires POSIX root permissions 0700 and checks the filesystem device
  before storage access; losing/changing it fails closed rather than recreating
  directories on the system disk.
- A process-lifetime advisory lock excludes another independent capture runtime
  on the same root. The SQLite journal binds the root to Backend origin + Robot ID.
  Do not share it across robots, edit it externally or place it on NFS.
- SQLite uses WAL and synchronous=FULL. The caller commits STARTED before touching
  the camera. Complete JPEG bytes go to exclusive UUID.part, then file fsync,
  rename to UUID.jpg and directory fsync, before journal LOCAL_READY.
- Canonical files are never overwritten. AI and uploader verify the immutable
  manifest before reading and hold an in-process reader guard for the entire
  operation. Every consumer in this runtime must use the store read context.
  External tools reading files directly do not participate in this guard.
- A crash after rename but before manifest commit adopts the complete file on
  restart. A partial file is never promoted or uploaded.
- A crash after STARTED with no complete file becomes CAPTURE_OUTCOME_UNKNOWN and
  is reported FAILED; the same UUID is never captured again. This intentionally
  sacrifices automatic recapture where the camera outcome cannot be proved.
  Exactly-once camera execution across sudden power loss cannot be guaranteed.
  A new deliberate attempt needs a new request UUID.
- Finding CAPTURING without a local journal also fails conservatively; do not
  delete/reset the journal to recover a job. Restore the same SSD/root instead.
- Reopening RUNNING AI requeues pure inference; AI may run again after interruption.
  A custom processor must be side-effect-free or dedupe effects by request UUID.
- Interrupted uploads retry the same ID and bytes, including when the server
  committed AVAILABLE but its response was lost. Only the existing uploader's
  verified AVAILABLE/MIME/size/SHA response marks upload AVAILABLE in the journal.
- Missing/corrupt canonical data blocks AI/upload as MISSING and requires review.
  Broken parts/uncertain jobs are retained for operator investigation, not silently
  discarded to reclaim space. Journal evidence remains after normal retention.

## AI adapter

Default `--ai scrfd` uses the existing local `FaceDetectorClient` subprocess and
its Pi model paths. It reads the finalized SSD JPEG, performs face detection only,
and stores a bounded private result in SQLite. It does not recognize identities,
call the VPS or require Internet. Actual model availability/inference remains a Pi
acceptance item. Model startup/failure leads to RETRY, never fake COMPLETED.

`--ai disabled` leaves AI PENDING and therefore prevents retention deletion.
Team AI can replace the injectable processor `(request_id, path) -> JSON result`;
an AI-service HTTP adapter is not implemented in this change. The runtime holds
the reader guard until the processor returns. Transient exceptions retry with
backoff; only explicit `TerminalAiError` makes a failure retention-eligible.
No raw credentials, upstream exceptions or AI results are printed by the runner.

## Retention and delete

The initial policy is deliberately fixed:

1. AI is COMPLETED or explicitly FAILED_TERMINAL.
2. VPS upload was verified AVAILABLE.
3. At least seven days have elapsed since the later AI/upload completion time.
4. No cooperating worker is reading the file.

DELETING intent is journaled before unlink; directory fsync precedes DELETED.
Restart completes interrupted deletion idempotently. Retention does not change
Backend quota or call VPS delete. FE Delete still deletes only the VPS copy and
does not send a Pi-delete command. No remote deletion/sync protocol is added.
AVAILABLE is a historical upload confirmation, not perpetual proof of VPS liveness.

Free space below 20% warns; below 10% pauses new claim/capture. Existing AI/upload
still run. No emergency deletion bypasses retention. Accurate system time is
required for the seven-day policy; restore/NTP/SSD behavior needs hardware tests.

## Opt-in run on Pi (after approved Backend availability)

Set actual SSD mount/root and the existing gateway uploader configuration. Example
paths below are placeholders; check the real mount before creating the directory.

```bash
mountpoint -q /mnt/ssd && sudo install -d -o ubuntu -g ubuntu -m 700 /mnt/ssd/hsmibot-media
export HSMIBOT_CAPTURE_SSD_MOUNT=/mnt/ssd
export HSMIBOT_CAPTURE_ROOT=/mnt/ssd/hsmibot-media
export HSMIBOT_MEDIA_UPLOAD_URL=https://backend.example
export HSMIBOT_MEDIA_ROBOT_ID=2
export HSMIBOT_ROBOT_GATEWAY_KEY_FILE=/etc/hsmibot/robot-gateway.key

cd ~/ros2_ws
colcon build --packages-select robot_agent
source install/setup.bash
ros2 run robot_agent robot_media_capture --preflight-only
ros2 run robot_agent robot_media_capture --ai scrfd
```

Preflight checks mount and configuration only; it does not prove HTTP, camera,
durability, AI readiness or hardware performance. No systemd service is installed
and no existing camera/Mission service is restarted automatically. The worker uses
the existing `/aurora/rgb/image_raw` ROS topic via its own node/subscription.
Do not run it against a Backend lacking V60 endpoints.

The standalone command above is for an isolated camera-only acceptance session.
The managed FULL integration below owns its worker through the existing launch
process group. A separately started runner is still an unmanaged conflict. The
legacy Step capture uploader retains its previous behavior; this new independent
path uses SSD retention and the durable journal.

## Managed FULL supervisor (opt-in)

Integration applies to [scripts/robot-up](../../scripts/robot-up),
[robot-status](../../scripts/robot-status) and [robot-down](../../scripts/robot-down).
No existing session, systemd service or host configuration is changed automatically.
The alternate boot-service scripts under ops/bringup have not been configured for
this capability; automatic boot-service activation/reboot acceptance is a separate
deployment step. Existing mutual exclusion between session and systemd owners stays
in force.

1. Provision/mount the real SSD on the Pi host first. The retained ROS container
   must have a writable bind mount of that SSD (or a directory on it) at the exact
   container path HSMIBOT_CAPTURE_SSD_MOUNT. Its private capture root must already
   exist with mode 0700 and be writable by ubuntu inside the container. Mount and
   container provisioning are manual; the supervisor creates neither.
2. Merge [example settings](../config/media-capture.env.example) into the existing
   private host /etc/hsmibot-full/effects.env (0600), preserving existing settings.
   Configure uploader credentials and staging origin. Key-file paths refer to the
   container filesystem. Keep HSMIBOT_CAPTURE_ENABLED=false until staging is ready.
3. After staging approval, use HSMIBOT_CAPTURE_ENABLED=true (exact lowercase
   true/false). SSD/config checks run as ubuntu in the container before FULL launch.
   Host validation also inspects Docker's source mount: it must be a writable bind
   backed by a mounted host filesystem distinct from the host system disk. A bind
   of an ordinary system-disk directory cannot pass as SSD merely because it is
   a mount inside Docker. Missing/ambiguous mount evidence refuses startup.
   A Pi booting directly from NVMe ext4 may use its existing workspace bind on
   that SSD by explicitly setting HSMIBOT_CAPTURE_HOST_FS_UUID. Host verification
   requires the pinned UUID, ext4 and a real /dev/nvme... block device. The same UUID
   on an SD card is rejected. This explicit profile permits the SSD to also be the
   boot filesystem; without a pin, system-filesystem sources remain refused.
4. The session records the enable flag and public root/mount mapping; launch gets
   explicit values from this validated snapshot. Later env-file edits cannot switch
   this session to an unchecked root. Credentials remain passed by private env-file
   path, never copied into process arguments or the session record.
   The optional host NVMe UUID pin is frozen with the storage mapping too.

```bash
./scripts/robot-up
./scripts/robot-status --json
./scripts/robot-down
```

Starting without --approve-live leaves navigation localization unasserted as before.
The supervisor starts one capture process inside the FULL launch group, with ROS
launch respawn after 5 seconds. robot-down signals only its owned launch/group and
escalates as required; outsiders are not signaled. A full managed restart is down
then up. The worker stops accepting new work between jobs/consumer stages when
ROS shuts down; interrupted work remains in the SSD journal for recovery.

The read-only status probe observes /media/capture/status. When enabled, it requires
one managed process, one /robot_media_capture node, exact heartbeat publisher
ownership, a heartbeat within 3 seconds and worker progress within 120 seconds.
Progress is refreshed between operations, so a long backlog does not look stalled
merely because the entire pass is unfinished. No root paths, credentials, journal
tokens or AI results are included in that heartbeat.

A paused/missing/stalled media worker is a DEGRADED media capability. Independent
media does not grant motion authority or alter motor/navigation endpoint checks;
motion_ready still requires their existing evidence. Unknown core evidence,
unmanaged processes and duplicate ROS nodes still block readiness. A healthy media
heartbeat proves only worker/storage liveness, never AI success or VPS AVAILABLE.

## Acceptance sequence and evidence still required

Start with one real JPEG from Aurora930 Pro on Pi 5. Record request UUID, Media ID,
local manifest, journal states and Backend metadata; never record the Gateway key.

| Scenario | Required observation |
| --- | --- |
| Normal | One capture; AI reads finalized JPEG; VPS returns matching AVAILABLE |
| Internet absent after local capture | AI completes locally; upload remains retryable; same file retained |
| Claim/result/upload response lost | Same token/Media ID/bytes reused; no extra capture or quota charge |
| Restart before/after file rename | Complete file recovered or outcome marked unknown; no recapture |
| Restart during AI/upload | Consumers resume independently; captured file remains unchanged |
| Seven-day retention with reader | No deletion until both consumers finish and last reader closes |
| SSD absent, space <10%, write ENOSPC | No root-disk fallback or false LOCAL_READY/AVAILABLE |

Offline tests use a synthetic camera/AI and a real loopback HTTP contract fixture.
The fixture's single charge counter is not proof of PostgreSQL quota enforcement.
Linux subprocess SIGKILL tests cover process death, not electrical power loss.
No real Pi/camera/model/broker/VPS, SSD disconnection, real ENOSPC or video
performance acceptance is implied. Backend, migration and legacy ownership P0
remain separate release gates.

## Local verification (2026-11-09)

FULL supervision checkpoint:

- Linux Python 3.10: Ops 397 tests + 323 subtests PASS, 0 failures/errors; 8 skipped
  because real ROS 2 Humble launch/message packages are unavailable. JUnit counts
  728 cases including subtests and skips; skipped cases are not PASS evidence.
- Robot Agent offline: 411 PASS, 0 failures/errors/skips in the executed set. Includes
  independent JPEG regression, cooperative shutdown, progress and supervision checks.
  The existing ten ROS/device/linter files remain explicitly excluded as in CI.
- Targeted supervisor/launch/capture checks: 182 tests + 108 subtests PASS before
  adding host bind-source validation; the full run above covers that final addition.
- Tests ran on a disposable source snapshot with shell/YAML CRLF normalized to LF;
  the canonical map YAML LF checksum matches its existing registry. Repository shell,
  map and migration files were not changed for this normalization. The test environment
  also includes the driver's Python package path for isolated RRC fixture imports.
- Initial focused failures included private-env refusal reporting and a positional
  preflight test fixture; both were fixed. Other initial snapshot failures were due
  to CRLF/package-path setup and are accounted for above, not silently skipped.
- No Pi, SSD, Aurora930 Pro, actual SCRFD model, live Backend or automatic boot-service
  acceptance was run. No commit, deployment, Backend expansion or production V60
  migration was performed in this checkpoint.

Earlier JPEG-only checkpoint:

- Linux Docker, Python 3.10: 395 offline Robot Agent tests PASS, 0 failures/errors/
  skips before supervision integration. Includes 46 independent capture tests; real loopback
  HTTP, SIGKILL/restart, cross-process root locking, offline AI consumption,
  checksum mismatch, missing SSD file, interrupted deletion and seven-day retention.
- The same ten ROS/device/linter test files excluded by the existing
  [offline workflow](../../.github/workflows/robot-offline-tests.yml) were explicitly
  excluded here too. Their exclusion is not hardware or ROS runtime acceptance.
- Initial Windows subset: 33 PASS, 3 Linux-only skips before the final additional
  edge cases. Final acceptance evidence above comes from Linux.
- A first broad container invocation failed test collection because jsonschema
  was missing; rerunning with the repository requirements-test.txt resolved it.
- Production Backend source was not extended, V60 was not deployed, and no Pi,
  live camera, actual AI model or real PostgreSQL quota was exercised by this run.
