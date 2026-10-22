# G4 fresh-attempt preparation, 2026-10-23

Preparation is offline only. No Docker build/container, ROS, Gateway, Agent,
Backend, hardware, login, TLS connection, API call or dispatch was run. Every
Docker, provisioning, SSH and live command below is presented for later use;
none was executed during this preparation. A live window requires separate
approval naming the attempt, image digest and eligible Backend fixture. CLI
approval flags record that decision; they do not grant approval themselves.

## Finding and remaining uncertainty

The operator reports the previous container exited 70, OOMKilled=false,
RestartCount=0, with a zero-byte saved `runtime.log`. The old helper used
`subprocess.run(capture_output=True)` and returned only stdout. Docker sends a
container's stderr through Docker CLI stderr, so Python's sanitized failure line
was discarded by both monitoring and evidence collection. An empty saved file
therefore does not prove the Docker daemon's log was empty. No old evidence was
read, modified, copied over or deleted in this preparation.

The actual exception remains unknown. The previously pinned image
`sha256:a9387431a4ee508ecc3850190023279c683b9e03653d123d8ba6286ee23bb545`
was built from `dcad5532d813`, before `ad93581` added exception locations. A
source-only update cannot change it. The parent also previously propagated a
silent child's 70 without emitting its own exit diagnostic. Its caught launch
or cleanup errors could also produce 70. These are plausible paths, not proof
of which failed. OOM/restart evidence does not establish an application cause.

The fix captures both Docker log streams, preserves restart-policy evidence,
and emits flushed stderr diagnostics for entrypoint setup, staging verification,
child spawn/supervision, nonzero child exit, runtime exception and failed cleanup.
Python exception diagnostics contain only type, sanitized basename and line;
they omit exception text, tracebacks, locals, config and authorization contents.
Agent cleanup disarms first and attempts every owned resource even if an earlier
close fails. Parent process-group cleanup retains its bounded SIGINT/KILL/reap
behavior and treats incomplete cleanup as failure. Nothing deletes state.

## Preserve the consumed attempt; use a separate identity

Do not remove, chmod, reset, restart, overwrite or reuse anything belonging to
the previous attempt, including its Backend WorkflowRun/probe/command, original
enrollment, authorization, CID/container, SQLite/WAL, logs and evidence. Do not
touch the untracked file whose name is `tructure"`.

The existing script now requires `--attempt`, `--image-id` and
`--source-revision` for `pi`/`mac`. For example, `g4-20261023-b` selects:

| Item | New host identity |
| --- | --- |
| Enrollment, CID, state, evidence | `/var/lib/robot-gateway-g4-g4-20261023-b/` |
| Private config/token/CA/new authorization | `/etc/robot-ops/g4-g4-20261023-b/` |
| Empty media | `/var/lib/robot-gateway-g4-media-g4-20261023-b/` |
| Container | `hsmibot-g4-wait-1s-g4-20261023-b` |

Host mounts map to the unchanged canonical container paths
`/var/lib/robot-gateway-g4`, `/etc/robot-ops/g4` and
`/var/lib/robot-gateway-g4-media`. The existing policy/config/mount validators,
production guard hash, DDS domain 200/localhost/Fast DDS, single execution ledger,
durable Agent claim and O_EXCL enrollment/authorization checks stay in force.
Selecting a name does no I/O and grants no execution. A consumed name cannot be
rearmed. The two known obsolete G4 image IDs are rejected for fresh attempts.
Pi requires the supplied full revision to equal clean tracked HEAD and the
image's revision label; Mac verifies the same digest/revision/attempt/script hash
before its sole trigger. Untracked files never enter the committed build context.

Backend operator prerequisite: retain the old run and used probe unchanged and
confirm a separately eligible, unconsumed WAIT fixture under House 1 / robot 1.
Its workflow/task-step definition IDs must be supplied explicitly with
`--workflow-id` and `--task-step-id`. The response must contain new persisted
`runId`/`stepRunId`; these alone become authorization wire IDs. Definition IDs
must never substitute for them. The fixture still contains exactly one enabled
CONDITION/WAIT, params `{"duration_seconds":1}`, timeout 10 seconds, no active
run or used probe for that fixture, and the existing OWNER/TLS/staging gates.

This repository has no current Backend source/DB snapshot or verified fixture
creation endpoint. Whether its wait-probe supports a fresh fixture after the
previous attempt remains unverified. The operator must establish that eligibility
using existing reviewed Backend tooling before approval. If the Backend guard
prevents another probe, stop; do not clear the old probe, mutate its run, weaken
the guard or try the request again. The script has no Backend reset operation.

## Image build and pinning commands for the Pi

Build from the commit containing this preparation, with clean tracked sources.
This was inspected and prepared, **not built** here: a BuildKit build executes
build steps and is outside this offline-only task. Obtain approval for that
operation separately. No new digest or native-image validation is claimed.

```bash
set -e
cd /home/hsmibot/GFA26SE22-HSMIBot
G4_SOURCE_REVISION=$(git rev-parse HEAD)
G4_ATTEMPT=g4-20261023-b
G4_BUILD_EVIDENCE="$PWD/share/g4-build-$G4_SOURCE_REVISION-$G4_ATTEMPT"
bash ops/container/gateway-build.sh --build-staging \
  --base-image gfa26se22-hsmibot-gateway@sha256:78e30d9e5155fefd30c0a6d111b4c4764f282cdb55653fcea7eee7a08a8b4e31 \
  --approved-image-id sha256:78e30d9e5155fefd30c0a6d111b4c4764f282cdb55653fcea7eee7a08a8b4e31 \
  --builder default --profile g4 --evidence-dir "$G4_BUILD_EVIDENCE"
G4_IMAGE_ID=$(python3 -I -c 'import json,sys; print(json.load(open(sys.argv[1]))["Id"])' \
  "$G4_BUILD_EVIDENCE/image.json")
/usr/bin/docker --host unix:///var/run/docker.sock image inspect "$G4_IMAGE_ID" \
  --format '{{.Id}} {{.Os}}/{{.Architecture}} {{json .Config.Labels}} {{.Config.User}} {{json .Config.Entrypoint}} {{json .Config.Cmd}}'
```

Retain build evidence and approve the resulting **digest**, not a mutable tag.
Check linux/arm64, profile `G4_WAIT_1S_ONLY`, revision exactly
`$G4_SOURCE_REVISION`, user `ubuntu`, inherited production entrypoint
`["/opt/robot-gateway/gateway-entrypoint.sh"]`, and CMD `["--help"]`. Pi repeats
those checks before creating the new stopped container. Do not use an older
digest, patch files into an image, retag old images, or update production defaults.

The existing build wrapper exports and hashes the entire pinned local OCI parent,
requires the local native ARM64 default builder, denies remote sources with a
negative policy check, builds with network=none/pull=false, archives only committed
sources and refuses an existing revision tag/evidence directory. The G4 Dockerfile
inherits the production guard and pinned dependencies, rebuilds the real Gateway,
and copies only staging code and the existing minimal WAIT Agent closure. No
Dockerfile/build workflow change is needed. Do not rerun a build over its evidence.

After reviewing the build output, save a new public pin file (exclusive create):

```bash
set -e
python3 -I - "$G4_BUILD_EVIDENCE" "$G4_ATTEMPT" <<'PY_PIN'
import json, pathlib, sys
evidence = pathlib.Path(sys.argv[1])
image = json.loads((evidence / 'image.json').read_text())
source = json.loads((evidence / 'preflight.json').read_text())
with (evidence / 'approved-pin.json').open('x') as out:
    json.dump(dict(attempt=sys.argv[2], image_id=image['Id'], source_revision=source['revision']), out)
    out.write('\n')
PY_PIN
```

## Fresh Pi provisioning commands for the approved identity

Provisioning below creates only new paths and refuses existing paths. Supply
the protected robot token and trusted CA through the existing secure provisioning
process into the **new** private directory, UID/GID 1000, mode 0600, regular files
with no links. Do not copy the old authorization or put OWNER credentials on Pi.
The YAML uses canonical container paths and needs no path substitution.

```bash
set -e
sudo python3 -I -B - <<'PY_DIRS'
import os
from pathlib import Path
paths = ('/etc/robot-ops/g4-g4-20261023-b',
         '/var/lib/robot-gateway-g4-g4-20261023-b',
         '/var/lib/robot-gateway-g4-media-g4-20261023-b')
for raw in paths:
    p = Path(raw)
    assert not p.exists() and not p.is_symlink() and p.resolve() == p
for raw in paths:
    p = Path(raw)
    p.mkdir(mode=0o700)
    os.chown(p, 1000, 1000)
state = Path(paths[1]) / 'state'
state.mkdir(mode=0o700)
os.chown(state, 1000, 1000)
PY_DIRS
python3 -I -B - <<'PY_CONFIG'
import os
from pathlib import Path
source = Path('ops/config/g4-wait-1s-gateway.yaml.example')
target = Path('/etc/robot-ops/g4-g4-20261023-b/gateway.yaml')
fd = os.open(target, os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW, 0o600)
with os.fdopen(fd, 'wb') as out:
    out.write(source.read_bytes())
PY_CONFIG
```

Review the process inventory and DDS isolation as in the
[original procedure](g4-final-one-shot.md). No normal Agent, motor, sensor, Nav2,
ROS CLI/daemon or other DDS peer may run. No Docker container may be running;
the original stopped container must remain. Do not start Backend as part of
this script; its separately approved staging service, TLS proxy, protected token
hash/expiry and OWNER access must already be ready with the reviewed flags.

## Mac command for one separately approved live window

Copy the matching script, new public CA and reviewed pin using the existing
verified SSH host key. Run these preparation commands only after provisioning;
substitute the actual build evidence path recorded above for the required value.

```bash
set -e
G4_PI_SSH=hsmibot@hsmibot
G4_MAC=/Users/thanhnh/hsmibot-be-staging
G4_MAC_PREP="$G4_MAC/g4-prep-g4-20261023-b"
: "${G4_BUILD_EVIDENCE:?set the absolute Pi build evidence path from the build above}"
mkdir -m 0700 "$G4_MAC_PREP"
scp -o BatchMode=yes -o StrictHostKeyChecking=yes \
  "$G4_PI_SSH:/home/hsmibot/GFA26SE22-HSMIBot/ops/g4_one_shot.py" "$G4_MAC_PREP/g4_one_shot.py"
scp -o BatchMode=yes -o StrictHostKeyChecking=yes \
  "$G4_PI_SSH:/etc/robot-ops/g4-g4-20261023-b/ca.pem" "$G4_MAC_PREP/ca.pem"
scp -o BatchMode=yes -o StrictHostKeyChecking=yes \
  "$G4_PI_SSH:$G4_BUILD_EVIDENCE/approved-pin.json" "$G4_MAC_PREP/pin.json"
chmod 0600 "$G4_MAC_PREP/g4_one_shot.py" "$G4_MAC_PREP/ca.pem" "$G4_MAC_PREP/pin.json"
G4_ATTEMPT=$(python3 -I -c 'import json,sys; print(json.load(open(sys.argv[1]))["attempt"])' "$G4_MAC_PREP/pin.json")
G4_IMAGE_ID=$(python3 -I -c 'import json,sys; print(json.load(open(sys.argv[1]))["image_id"])' "$G4_MAC_PREP/pin.json")
G4_SOURCE_REVISION=$(python3 -I -c 'import json,sys; print(json.load(open(sys.argv[1]))["source_revision"])' "$G4_MAC_PREP/pin.json")
```

**Do not execute the following without separate live approval.** Set the two
definition IDs to the Backend operator's approved eligible fixture; no values
are guessed here. The existing password remains mode 0600 on Mac. Python 3.10+
is required; this preparation's tests use host Python, not Mac/native ROS.

```bash
set -e
: "${G4_WORKFLOW_ID:?set the approved eligible workflow definition ID}"
: "${G4_TASK_STEP_ID:?set its sole approved WAIT task-step definition ID}"
python3 -I -B "$G4_MAC_PREP/g4_one_shot.py" mac \
  --live-approved --dds-isolation-reviewed \
  --attempt "$G4_ATTEMPT" --image-id "$G4_IMAGE_ID" --source-revision "$G4_SOURCE_REVISION" \
  --workflow-id "$G4_WORKFLOW_ID" --task-step-id "$G4_TASK_STEP_ID" \
  --pi "$G4_PI_SSH" \
  --password-file "$G4_MAC/.g4-wait-owner.password" \
  --ca-file "$G4_MAC_PREP/ca.pem" \
  --evidence-dir "$G4_MAC/g4-evidence-$G4_ATTEMPT"
```

Do not separately invoke Pi `pi` mode: Mac invokes it once through SSH. The
existing sequence remains one OWNER login (mobile client header), TLS/preflight,
one stopped-container creation, one POST `/api/houses/1/robot-realtime/wait-probe`,
runtime-ID binding, one Docker start, bounded observation, stop and copied-state
verification. The 5-second response / 8-second launch / 25-second observation /
120-second authorization bounds remain. No manual `step.dispatch`, retry,
additional readiness phase, daemon or hardware process is introduced.

If the request fails or its response is lost, retain both latches and all
evidence; the Backend may already have committed a new run. Never retry the
probe or start. Reconcile that new run without altering the previous one.

Emergency stop for **this new identity only**, from another Mac terminal:

```bash
ssh -T -o BatchMode=yes -o StrictHostKeyChecking=yes "$G4_PI_SSH" \
  "/usr/bin/python3 -I -B /home/hsmibot/GFA26SE22-HSMIBot/ops/g4_one_shot.py stop --attempt $G4_ATTEMPT --image-id $G4_IMAGE_ID"
```

Use only the reviewed fixed-alphabet pin values for the remote command. Stop
verifies the full CID, image, name and enrollment label before signaling it.
Bare `stop` refers to the old identity and is not this attempt's stop command.

## Separate evidence gates for E2E acceptance

| Gate | Required evidence; do not infer later gates from earlier ones |
| --- | --- |
| Gateway ONLINE / Agent READY | Fresh `realtime_state=ONLINE` and matching `g4_agent_readiness.ready=true` for the new run/workflow/step in `runtime.log`; no readiness loss or transport fault. This is local scoped graph readiness; wire Agent readiness remains UNKNOWN. |
| Exactly one WAIT and StepResult | Copied journal has one `step.dispatch` inbox row, one execution bound to that command, durable `g4_agent_used`, matching new `g4_binding`, RESULT_OBSERVED, and exactly one correlated `step.result` SUCCEEDED with error=null and output `{action:WAIT,duration_seconds:1,reason:DELAY}`. Integer 1 is the handler's requested duration, not a claim of exactly 1.000 seconds wall-clock timing. |
| Gateway durable outbox ACK | Copied SQLite integrity_check=ok; result row acked=1; every reliable outbox row acked=1; meta acked=seq. Match `command_id`, `result_id`, `stream_id`, `result_seq` in Mac `pi-outcome.json` to Pi `journal.json`. Dispatch admission ACK alone does not prove completion. |
| Backend database SUCCEEDED / durable receipt | Independently export the same new WorkflowRun and StepRun as SUCCEEDED, matching WAIT output, one GatewayCommand with that dispatch ID and matching runtime IDs; one effective result receipt for result ID/stream/seq, `applied_to_workflow=true`, and `robot_realtime_stream.committed_seq >= result_seq`. Verify committed message/history/workflow effects reference the same command/result; no duplicate application. Use a separate DB session/transaction after commit, not a UI cache or log. Backend must commit receipt, effects and contiguous cursor before sending PERSISTED. An ACKed ignored/late result fails this gate. |
| Container STOPPED / state retained | `stopped.json`: Running=false, OOMKilled=false; `restart-policy.txt`: `0 no`; container/CID/enrollment retained, authorization mode 000, original SQLite/WAL retained, copied-state evidence readable. A SIGKILL may prove containment but requires reconciliation; it is not evidence of graceful runtime completion. |

The script's maximum success claim remains
`LOCAL_ACKED_WAIT; STOPPED; BACKEND_DATABASE_UNVERIFIED`. It never declares
Backend E2E PASS. Preserve the independent sanitized Backend DB export alongside
Mac evidence before declaring the objective achieved. Current schema/DB tooling
is not present here, so no speculative SQL columns or unverified status HTTP
route is supplied. Prior Backend run/probe rows must remain unchanged.

Offline verification (no pytest, no containers):

```bash
PYTHONPATH="$PWD/ops" python3 -m unittest discover -s ops/tests -p 'test_g4*.py'
PYTHONPATH="$PWD/ops" python3 -m unittest discover -s ops/tests
```

Preparation result: **52/52 focused G4 tests and 439/439 complete ops tests
PASS** on host Python 3.13.5. Real subprocess tests execute only local Python
or synthetic shell fixtures. Docker/SSH/HTTPS/ROS/hardware boundaries are mocked;
the stderr-only fixture reproduces the former empty capture. Checks cover exact
exception location, exit status, stderr sanitation, sealed-FD cleanup, bounded
stop escalation, continued owned-resource cleanup, silent child failure evidence,
new mount identities, consumed enrollment refusal and revision/handshake mismatch
rejection. Native image, live DDS, real Mac Python and Backend DB remain unverified.
