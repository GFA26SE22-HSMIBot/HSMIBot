# Final G4 WAIT-only one-shot procedure

**Historical first-attempt procedure. That enrollment has been consumed.** Use
[fresh-attempt preparation](g4-fresh-attempt.md) for subsequent work. Preserve
this record and the original image, container, authorization, state and evidence;
the old commands below are not instructions to replay the first attempt.

**PREPARATION ONLY. No G4 login, TLS preflight, trigger, ROS, Gateway or Agent
runtime was executed while preparing this procedure.** Run the live command only
after separate explicit approval covering preflight, the single REST trigger,
G4 startup, observation and shutdown. The flag `--live-approved` records that
operator decision; it does not constitute approval by itself.

One stdlib Python script, [ops/g4_one_shot.py](../../../ops/g4_one_shot.py), runs
on both Mac and Pi. It supersedes the earlier manual G4 command proposals.

## Required corrected image

The earlier G4 image
`sha256:854c4f58c3a3a7f8424fbf30e6c4f7ca857851826a4e632d72376c87233d7f93`
rejects colons in authorization IDs. New tests against its actual validator
confirmed that it cannot accept `workflow-run:<runId>` / `step-run:<stepRunId>`.
The earlier source/fixture comparison missed this staging authorization boundary.
Do not use that image for the real Backend E2E or mount a patch over its policy.

The minimal staging-only correction in `dcad553` requires the exact Backend
prefixes and canonical positive signed-64-bit runtime IDs. It rejects raw fixture
IDs, other prefixes, whitespace, zero, leading zeroes and oversized IDs. Production
Gateway/Backend gates, WAIT restriction, single-admission ledger and Agent claim
are unchanged. The original image is retained.

Use **only** this newly built and verified native ARM64 image:

```text
Tag: gfa26se22-hsmibot-gateway:g4-staging-dcad5532d813
ID:  sha256:a9387431a4ee508ecc3850190023279c683b9e03653d123d8ba6286ee23bb545
```

Image checks passed: Python 3.10.12, seven exact dependency pins, installed
Gateway hashes, immutable staging/WAIT-only Agent closure, inherited production
layers/guarded defaults, actual prefixed-ID acceptance and malformed-ID rejection.
All **426 offline tests PASS** on host Python 3.13 and native ARM64 Python 3.10.
See [sanitized evidence](g4-one-shot-evidence.json); raw records are under
`/tmp/g4-one-shot-prep/`. Later script/docs commits do not change image source
revision `dcad5532d813`.

The subsequent OWNER login client correction passed **428 offline tests** on
native Pi ARM64 Python 3.10.12 (unchanged image, network disabled, Python test
entrypoint only) and host Python 3.13.5. Mocked HTTPS regression tests assert the
exact login headers and unchanged WAIT probe request. Logs are under
`/tmp/g4-owner-client-type-u7Gxd4/`. Mac Python 3.14 was unavailable here;
runtime compatibility on that platform remains unverified. The corrected script
SHA-256 is `02079af9e3fa852c73c890fd2950e609acc87befe8a317952f1f4a87a7fd52d3`.
Copy this current script to Mac using the preparation commands below before any
separately approved attempt. Preserve all previous failed-attempt evidence.

## Before the approved window

G1 results supplied by the operator: approximately 41 seconds, ONLINE, no OOM or
restarts, inbox/executions/outbox 0/0/0, stopped and authorization revoked.
Backend heartbeat persistence remains **unverified**. This is not G4 readiness.

Confirm the existing Backend staging deployment uses the reviewed G4 contract
(snapshot HEAD `7e26be2`, including `a8c3339`), with these actual Spring properties:

```text
spring.profiles.active=staging
app.robot.realtime.enabled=true
app.robot.realtime.allow-new-steps=true
app.robot.realtime.staging-wait-test-enabled=true
app.robot.realtime.wire-id=hsmibot
app.robot.realtime.db-robot-id=1
app.robot.realtime.require-tls=true
app.robot.realtime.heartbeat-seconds=2
app.robot.realtime.presence-seconds=7
```

Retain existing protected robot-token hash/expiry and House OWNER authentication.
Do not alter production gates. Confirm fixture House 1 / robot 1 / workflow 1 /
task-step 1 is unchanged, with one enabled CONDITION/WAIT, params exactly
`{"duration_seconds":1}`, timeout 10 seconds, and no existing run or used probe.
The Backend may reject its one-shot even when Pi preparation is valid.

On the Pi, use the existing separate G4 paths below. If directories are missing,
provision only those staging directories, as UID 1000, before the window:

```bash
cd /home/hsmibot/GFA26SE22-HSMIBot
python3 - <<'PY_CHECK'
from pathlib import Path
for raw in ('/etc/robot-ops/g4', '/var/lib/robot-gateway-g4',
            '/var/lib/robot-gateway-g4/state', '/var/lib/robot-gateway-g4/evidence',
            '/var/lib/robot-gateway-g4-media'):
    path = Path(raw)
    assert path.resolve() == path and not path.is_symlink()
PY_CHECK
sudo install -d -o 1000 -g 1000 -m 0700 \
  /etc/robot-ops/g4 /var/lib/robot-gateway-g4 \
  /var/lib/robot-gateway-g4/state /var/lib/robot-gateway-g4/evidence
sudo install -d -o 1000 -g 1000 -m 0755 /var/lib/robot-gateway-g4-media
python3 -I -B ops/g4_one_shot.py --help
```

`/etc/robot-ops/g4/gateway.yaml`, `token` and `ca.pem` must already be securely
provisioned regular files, UID 1000, mode 0600, without links. Use the committed
`ops/config/g4-wait-1s-gateway.yaml.example` configuration. `token` is the robot
WSS bearer, **not** the OWNER JWT. Do not move OWNER credentials onto Pi. Public
CA trust must match `thanhnhs-macbook-pro.tailefcec3.ts.net`. The script reads the
robot token only through the unchanged image's verify/runtime entrypoints; it
never hashes, prints or copies it into evidence.

Require empty G4 `state` and media directories, no authorization file, CID file,
`one-shot.enrolled` latch or existing `hsmibot-g4-wait-1s` container, and no running
Docker containers. Retain previous G1/SB02C/production evidence. Do not reset or
reuse any previously used G4 state. Review the host process inventory and confirm
no other ROS/DDS peers in domain 200 and no normal Agent, Nav2, sensors or motor
processes. Do not run ROS CLI/daemon during the window. Pi memory cgroups remain
unsupported; CPU/PID limits do not prove a RAM bound.

Actual DDS graph discovery cannot be proved by import-only preflight. The script
verifies domain 200, Fast DDS and localhost-only configuration using the real
`--verify` entrypoint and reports `DDS_BACKEND_UNVERIFIED`. The existing G4 graph
and fresh-proof gates must then pass inside the sole Gateway/WAIT-only executor
before dispatch. No extra ROS probe, publisher, fake readiness or hardware adapter
is introduced.

On Mac, Python must be 3.10 or later. The existing password is
`/Users/thanhnh/hsmibot-be-staging/.g4-wait-owner.password`, mode 0600. The script
logs in once as `g4-wait-owner@staging.hsmibot.invalid` at `/api/auth/login` using
`email`/`password`, reads `data.accessToken`, and keeps that JWT only in memory.
Only this login request sends `X-Client-Type: mobile`. The operator confirmed
HTTP 403 without it and HTTP 200 with it over verified HTTPS. The WAIT probe
retains its existing JSON and Bearer headers without `X-Client-Type`.
It requires subject `2`, more than 60 seconds remaining, and expiry within 15
minutes; a different staging issuer TTL is a blocker before the probe, not a
reason to bypass the check. JWT claim checks are sanity checks on the authenticated
TLS response; the Backend still verifies signatures and OWNER access. Confirm
this short-lived access-token policy before the window. No login response, password,
JWT, credential header or environment variable containing a credential is saved,
printed, put in process arguments, or transferred to Pi.

Prepare the exact same script and the public CA on Mac over an already verified
SSH host key. Use the Mac's existing verified Pi SSH destination; `hsmibot@hsmibot`
below applies if that name resolves to this Pi. Never automatically enroll a new
host key or accept a changed key to proceed.

```bash
G4_PI_SSH=hsmibot@hsmibot
G4_MAC=/Users/thanhnh/hsmibot-be-staging
scp -o BatchMode=yes -o StrictHostKeyChecking=yes \
  "$G4_PI_SSH:/home/hsmibot/GFA26SE22-HSMIBot/ops/g4_one_shot.py" "$G4_MAC/g4_one_shot.py"
scp -o BatchMode=yes -o StrictHostKeyChecking=yes \
  "$G4_PI_SSH:/etc/robot-ops/g4/ca.pem" "$G4_MAC/g4-ca.pem"
chmod 0600 "$G4_MAC/g4_one_shot.py" "$G4_MAC/g4-ca.pem"
python3 -I -B "$G4_MAC/g4_one_shot.py" --help
```

## One approved Mac command

**STOP HERE until live approval is explicit.** Do not run the following during
preparation. It includes the only login/trigger and the entire Pi lifecycle:

```bash
python3 -I -B /Users/thanhnh/hsmibot-be-staging/g4_one_shot.py mac \
  --live-approved --dds-isolation-reviewed \
  --pi "$G4_PI_SSH" \
  --password-file /Users/thanhnh/hsmibot-be-staging/.g4-wait-owner.password \
  --ca-file /Users/thanhnh/hsmibot-be-staging/g4-ca.pem \
  --evidence-dir "/Users/thanhnh/hsmibot-be-staging/g4-evidence-$(date -u +%Y%m%dT%H%M%SZ)"
```

The script performs this fixed sequence without manual copying inside the arm
window:

1. Mac obtains and checks the fresh OWNER JWT. One authenticated SSH session
   starts Pi preflight. Pi checks clean tracked sources, private files, empty
   dedicated storage, no running containers, pinned image and guarded defaults,
   and a real CA/hostname TLS handshake. No WSS request or robot credential is
   sent by that TLS-only check. The real image `--verify` checks Python/imports,
   config/token/CA, DDS configuration and actual bind-mount/filesystem isolation.
   Its separate **verify-only** authorization uses reserved maximum-ID placeholders;
   they are never written to the live authorization path or passed to `--run`.
   Pi creates the real stopped, restart=no container before acknowledging READY.
2. Mac verifies Pi's script SHA-256 matches its own. Pi records a monotonic start
   immediately before `begin_ack`; Mac bounds the SSH round trip and worst-case
   Mac/Pi clock difference to under one second before sending a probe. Backend
   clock must follow its Mac host. Mac's attempt latch and Pi's persistent
   enrollment prevent automatic rearming.
3. Mac sends **one** five-second-bounded HTTPS POST to
   `https://thanhnhs-macbook-pro.tailefcec3.ts.net/api/houses/1/robot-realtime/wait-probe`
   with `{"workflowId":1}` and the OWNER JWT. There are no redirects, retries,
   automatic re-login or command injection. TLS/proxy exposure of this REST path
   must already be configured; there is no fallback URL.
4. Mac validates the returned RUNNING workflow/robot definition IDs, sole QUEUED
   CONDITION/WAIT step and attempt 0. Only positive `data.runId` and the sole
   `data.tasks[0].steps[0].stepRunId` numbers cross the existing SSH channel.
   Control frames contain only run nonce/image/hash/timing/status metadata.
   Pi persists those two numbers and binds fresh authorization to
   `workflow-run:<runId>` / `step-run:<stepRunId>`. Definition IDs are never used
   as substitutes, even if actual generated numbers happen to be 1.
5. Pi refuses a response after five seconds from its conservative pre-POST
   monotonic start, rechecks config/CA/token metadata and empty state, fsyncs the
   exclusive live authorization, and makes exactly one `docker start` attempt.
   Start must return before eight seconds. Thus the procedure reserves at least
   22 seconds of the Backend's 30-second post-commit arm window; a CLI timeout is
   uncertain even if the daemon started the container. The queued command's own
   expiry can be tighter; the fixture timeout is 10 seconds, and the Backend's
   claimed wire TTL is five seconds. Cold-start/negotiation must fit those real
   deadlines. Nothing extends them or retries a missed window.
6. The unchanged image validates again, then starts only G4 Gateway plus the
   existing WAIT-only Agent. Existing scoped graph/readiness gates control the
   first Backend dispatch. Wire readiness stays UNKNOWN; there is no production
   FULL_READY claim. Pi watches only fresh logs, ONLINE and matching readiness,
   fails on readiness loss/transport fault/OOM/disconnect, and stops observing at
   25 seconds from begin. It never queries live SQLite or sends ROS commands.
7. Every exit stops only the full enrolled CID, after verifying its immutable
   requested image, name and enrollment label. Docker stop has a 20-second grace,
   bounded 25-second CLI wait; on failure only that CID can receive KILL (five
   seconds), followed by a five-second stopped-state check. A 120-second image
   authorization plus existing child supervision is independent containment if
   the controller is killed. Stop failure is **unconfirmed**, never success.
   Live authorization is revoked to mode 000 before stop to block delayed starts,
   and checked again afterward; container, CID, enrollment latch, image
   and original SQLite/WAL files are retained. Logs and stopped metadata are
   collected; SQLite checks/recovery run only on a state copy after confirmed stop.

No separate manual dispatch, second trigger, `docker start` retry, state reset,
container replacement, image retag, autostart, normal Agent or hardware launcher
is part of this procedure. On any failure, retain evidence and reconcile the
Backend run/probe and Pi enrollment manually before considering new work.

## Result, Backend acceptance and emergency stop

A successful script prints only:

```text
LOCAL_ACKED_WAIT; STOPPED; BACKEND_DATABASE_UNVERIFIED
```

This requires current-window ONLINE/readiness evidence, no OOM/restarts, confirmed
stop, exactly one correlated execution and durable Agent claim, one SUCCEEDED
WAIT result with integer duration 1 and default reason DELAY, and a completely
Backend-ACKed reliable outbox. It does **not** declare E2E PASS or persisted
heartbeats. Mac evidence contains sanitized IDs, clock bound, attempt marker and
Pi outcome. Pi evidence lives in `/var/lib/robot-gateway-g4/evidence/g4_<nonce>/`,
including preflight/TLS/image records, launch timing, runtime logs, stopped state,
state copy and journal summary. No credential files are copied.

Before declaring real Backend E2E PASS, the Backend operator must independently
verify the same WorkflowRun and StepRun are SUCCEEDED, their WAIT output matches,
and their single GatewayCommand/receipt/history effects are committed. Correlate
`command_id`, `result_id`, `stream_id` and `result_seq` from `pi-outcome.json` with
`robot_realtime_receipt` (applied_to_workflow=true) and the contiguous
`robot_realtime_stream.committed_seq`. An ACKed but ignored/late result can exist;
local ACK evidence alone must not substitute for the actual run statuses. Use
existing reviewed staging DB/run-view tooling; this snapshot supplies no verified
read-only run-status HTTP route. Preserve that operator export beside Mac evidence.

For emergency stop from another Mac terminal, use the same reviewed script on Pi:

```bash
ssh -T -o BatchMode=yes -o StrictHostKeyChecking=yes "$G4_PI_SSH" \
  'cd /home/hsmibot/GFA26SE22-HSMIBot && exec /usr/bin/python3 -I -B ops/g4_one_shot.py stop'
```

This verifies the enrolled CID/image/name/label, stops it with the same bounds,
revokes its staging authorization and retains state. It cannot start anything or
adopt production by name. Confirm stopped metadata before any manual evidence
copy if automatic collection failed. Do not remove latches, reset SQLite, restart
the container, activate production, or use another fixture automatically.
