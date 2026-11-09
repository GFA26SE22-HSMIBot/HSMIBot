# Pi JPEG hardware acceptance — 2026-11-09

Live target: Raspberry Pi 5 Model B Rev 1.1, aarch64, SSH to the user-supplied Pi.
No Backend/V60 deployment, production Media request, AI inference or motion
authorization was performed. Tests used the existing Aurora930 ROS driver and
an authenticated HTTP fixture on Pi loopback, with synthetic fixture IDs.

| Priority | Result | Direct evidence |
| --- | --- | --- |
| 1. SSD configuration/preflight | PASS for the tested NVMe-boot profile | Host NVMe UUID/source verified; actual FULL static preflight 11/11 PASS; wrong UUID rejected; missing workspace bind rejected in a private mount namespace, no fallback directory created |
| 2. FULL media runner lifecycle | PASS in FULL local phase; normal FULL startup remains BLOCKED | One managed runner, exact heartbeat publisher, RUNNING, progress age 0.804 s; owned shutdown exit 0; storage-root lock reacquired after shutdown |
| 3. Aurora930 JPEG | PASS for capture and byte integrity | One claim/capture cycle; real 640x400 JPEG, 78,644 bytes; OpenCV decodes it; SHA-256 agrees across SSD file, journal, HTTP fixture and downloaded copy; no .part remained |

## Storage topology and necessary correction

The Pi boots directly from the Toshiba KBG40ZNS256G NVMe SSD (238.5 GiB device).
Its ext4 filesystem `/dev/nvme0n1p2` is mounted at `/`, UUID
`8abab6b9-ef90-4fee-ae3d-91079bfae7c1`. Approximately 193 GiB was available at
inspection. No separate data SSD or SD filesystem was observed.

The initial guard deliberately rejected every host system-filesystem source. That
assumption rejects this real SSD too. The additive `HSMIBOT_CAPTURE_HOST_FS_UUID`
profile now permits it only with a matching host UUID, ext4 and a real
`/dev/nvme...` block device. A matching UUID on an SD device still fails. The existing
workspace bind maps the proven NVMe directory into `/home/ubuntu/ros2_ws`; no disk
was formatted, repartitioned or physically unmounted. Targeted profile tests:
20 PASS on Linux.

The negative hardware check removed only the container workspace bind in an
isolated private mount namespace. The real supervisor/container continued using
its original mount. Preflight rejected the missing bind and did not create a
fallback media directory. Physical SSD unplug/unmount was not attempted: this is
the boot filesystem, so that destructive availability scenario is not accepted
as tested.

The first ad hoc probe command omitted the DePtrum overlay and reported a missing
Aurora package. Running the actual supervisor source chain passed all 11 static
checks; the supervisor already sourced that overlay correctly.

## Lifecycle evidence and remaining FULL blocker

The initial managed session was recorded and confirmed Mission-inactive before
controlled shutdown. Pi source HEAD was `b3daf08`; the targeted patch applied
cleanly, preserving its existing upstream shutdown changes. Original versions of
the three changed tracked files were backed up on Pi before modification.

Normal FULL startup with media enabled passed preflight and reached LOCAL_READY,
then failed after starting Gateway:

```text
CORE_FAILED_AFTER_GATEWAY_START: odometry
ROLLBACK_COMPLETE
```

For bounded capture/lifecycle acceptance, the harness used the supervisor's same
preflight, owned session, launch, local-readiness and shutdown operations, and
stopped before starting Gateway/telemetry. No core gate was removed. That local
phase reached LOCAL_READY. The media process PID was 500 in launch process group
91; the sole status publisher was `/robot_media_capture`. Shutdown returned 0 and
the SSD root lock was released.

A final attempt to restore normal FULL with media **disabled** also reached
LOCAL_READY and failed with the same odometry error after Gateway start. This
does not identify the odometry root cause, but the failure is reproducible with
media disabled. Normal FULL operational acceptance is still open.

**Final Robot state: stopped by the supervisor's safety rollback.** Gateway,
telemetry and the owned ROS session were stopped. Localization was never asserted
with `--approve-live`, and no motion authority was granted.

## JPEG evidence

```text
Request UUID: e9fea432-8287-4974-828c-1c476d52dae2
Fixture-only Media ID: 900000001 (not a production Backend Media ID)
Resolution: 640 x 400
Size: 78644 bytes
SHA-256: 3c24bf752c9af90fa5ef1279441e7bb59383d1d7cafa75922089677fec7297f8
Capture claims: 1
HTTP fixture upload calls: 1
AI: PENDING (disabled for this hardware test)
VPS upload: NOT TESTED
```

The local fixture returned AVAILABLE only for its own received matching bytes.
This is not evidence of VPS publication, PostgreSQL quota accounting or a real
Backend capture lifecycle. The actual worker, camera, SSD file/journal and HTTP
client ran on Pi; camera and storage were not mocked.

The image was downloaded and its SHA-256 verified again. Its preview is dark/noisy;
this acceptance covers JPEG completeness/integrity, not recognition quality.

Retained image on Pi:

```text
/home/hsmibot/GFA26SE22-HSMIBot/ros2_ws/media/hardware-acceptance-20261109/objects/e9fea432-8287-4974-828c-1c476d52dae2.jpg
```

After the worker stopped, its fixture-bound journal/image directory was archived
under `media/hardware-acceptance-20261109`. A fresh private `media/independent`
directory was left empty for a future real Backend binding. No fixture journal
was reset/rebound to a real Backend. The fixture process was stopped and its
private test config was disabled. No global effects.env or boot service was enabled.

Private evidence/logs and original source backups are on Pi under:

```text
/home/hsmibot/.local/state/hsmibot-media-acceptance/20261109/
```

The reviewed contract and remaining integration gates are in
[independent capture operations](../../ops/mqtt/INDEPENDENT-CAPTURE.md).
Next gates are real staging V60 upload, AI processing and reboot/power-loss
acceptance. Odometry/FULL operational recovery remains a separate open gate.
No commit was created in this run.

## Follow-up scope: robot outside the deployment map

The operator confirmed that the robot is not currently in the deployment map
and that no map scanning is needed. Continue Media acceptance stationary: do not
run mapping, assert START pose or use `--approve-live` for this work.

The first follow-up SSH connection timed out. On the next attempt connectivity
returned and the Pi had just rebooted. All Robot containers were stopped, the
boot service was inactive, and no FULL session owner existed.

Ran the existing stationary launch with
`lidar:=false camera:=true vision:=false` in a bounded camera/Media session,
holding the supervisor lock. The tested graph contained only the acceptance
probe, three static-transform nodes, Aurora and the Media runner. No LiDAR,
RF2O/EKF, AMCL, SLAM, Nav2 or motor-controller nodes were started. FULL's
odometry gates were not changed. This does not close normal FULL acceptance.

| Check | Observed result |
| --- | --- |
| SSD after host reboot | PASS: actual Docker bind/root passed host NVMe UUID validation |
| Real JPEG | PASS: 640 x 400, 65,949 bytes; decoded and complete JPEG markers |
| Journal / HTTP fixture / downloaded copy | PASS: matching size and SHA-256 |
| Worker heartbeat | RUNNING; progress age 0.897 s before restart, 0.969 s after restart |
| Worker restart | PASS: same immutable file and LOCAL_READY / AVAILABLE journal state |
| Duplicate prevention | Exactly one claim, one result and one upload across both worker processes |
| Owned shutdown | Both workers and camera launch exited 0; container stop exited 0 |
| Final storage / ownership | Root lock reacquired, zero .part files, no FULL session, no running containers |

```text
Request UUID: 806e48de-5ff6-47a8-87db-a56a5253b090
Fixture-only Media ID: 900000001
SHA-256: 5a1fea76ad51026c0f28742ea800ebcf2c29c4f489d3e8c7b79e73618ee8e149
Pi evidence: /home/hsmibot/.local/state/hsmibot-media-acceptance/camera-only-20261109T173404/result.json
Pi image: /home/hsmibot/GFA26SE22-HSMIBot/ros2_ws/media/camera-only-20261109T173404/store/objects/806e48de-5ff6-47a8-87db-a56a5253b090.jpg
```

The new fixture-bound journal is isolated from the empty real-Backend root and
the earlier fixture archive. Its fixture server was stopped after acceptance.
AI remained disabled/PENDING; AVAILABLE is the loopback fixture's response,
not VPS publication. The worker restart test occurred after completed upload;
it does not prove recovery from a host reboot during capture or upload. No
Backend deployment, mapping, START-pose approval or commit occurred.
