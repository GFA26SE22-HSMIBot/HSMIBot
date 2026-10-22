# G1/G4 live command proposal and evidence

G4 update: use [fresh-attempt preparation](g4-fresh-attempt.md) after the consumed
first enrollment. The [first-attempt procedure](g4-final-one-shot.md) and its corrected
immutable image. The manual G4 blocks below are historical proposals, superseded
by the Mac/Pi orchestration. The old G4 artifact rejected Backend-prefixed IDs.
G1 live results were supplied by the operator after this document was written;
Backend heartbeat persistence remains unverified.


**Review only. None of these live commands was executed.** No build, runtime or
backend dispatch is authorized by committing this preparation. Commands target
the Pi's local Docker socket. No production tag, launcher, volume or hardware
container is modified. G4 uses one child with the real Gateway and existing
WAIT-only Agent; G1 starts only the real Gateway. Both stop at authorization
expiry without removing their container/state.

The 2026-10-22 native Pi builds and offline verification are recorded in
[g1-g4-build-verification-2026-10-22.md](g1-g4-build-verification-2026-10-22.md).
Live runtime and dispatch still need separate explicit approval. Before a window,
select the recorded separate immutable image IDs. The G1 recipe is `docker/robot-gateway-staging.Dockerfile`; the G4 recipe is
`docker/robot-gateway-g4-staging.Dockerfile`. Existing local resolver/build guards
still apply. Verify exact source revision, Python 3.10/ARM64 imports, pinned
dependencies and actual image contents; no image IDs are invented here.

Provision the selected profile's private files from its examples: owner UID
1000, mode 0600 `gateway.yaml`, `authorization.json`, `token`, plus reviewed
`ca.pem` matching the Mac WSS hostname. Set a fresh run ID, exact final YAML hash
and UTC expiry within 15 minutes. G4 additionally needs separately approved
backend workflow/step IDs and Agent/command authorization. Configured domains
must match below. Provision each distinct persistent root and its `state`
subdirectory with UID 1000, mode 0700; the root must also permit CID/evidence
creation by the operator. Provision an empty disjoint read-only media directory
and an `evidence` parent directory. Do not reuse production, SB02C, G1 or another
G4 run's state source. G4 will refuse a changed authorization against used state.

Run only one reviewed profile at a time. Confirm fresh host/container peer and
resource inventory, Tailscale routing, trusted TLS, and available cgroup limits
before approval. Host networking is proposed for the existing route. Localhost
DDS and dedicated domains reduce discovery, but are not an authentication layer.
No ROS CLI/daemon is needed for these commands; a CLI node can disarm G4's exact
graph check. Do not launch stationary bringup or normal robot-up/Agent/hardware.

## Select exact inputs and capture pre-run evidence

Use this in a new Bash shell. The built IDs are:

```bash
export G1_IMAGE_ID=sha256:2b5e5ae2e5438742f87468153e3b8f933456814321c3f218b6494b4cfbf5eeb5
export G4_IMAGE_ID=sha256:a9387431a4ee508ecc3850190023279c683b9e03653d123d8ba6286ee23bb545
```

For G4, complete static preparation before the **separately approved** Backend
wait-probe trigger. That trigger creates/starts the runs and arms only a 30-second
gate. Immediately bind the response's `runId` / `stepRunId` as
`workflow-run:<runId>` / `step-run:<stepRunId>`, generate fresh authorization, then
launch the image within that gate and the actual queued-command expiry. Do not
use fixture `workflow_id=1` / `task_step_id=1` as wire IDs. Do not start G4 with
invented runtime IDs. Exact trigger and authorization commands are in the build
verification report linked above. No second trigger or blind retry is permitted.

Set `STAGING_PROFILE=g1` for G1, or `g4` only for an
approved G4 window. Set the matching image variable to its approved full local
image ID. The shell variables below are reused by the remaining blocks.

```bash
set -euo pipefail
umask 077
STAGING_PROFILE=${STAGING_PROFILE:-g1}
case "$STAGING_PROFILE" in
  g1)
    STAGING_IMAGE_ID=${G1_IMAGE_ID:?Approved G1 full image ID required}
    STAGING_NAME=hsmibot-g1-connect-only
    STAGING_DOMAIN=199
    ;;
  g4)
    STAGING_IMAGE_ID=${G4_IMAGE_ID:?Approved G4 full image ID required}
    STAGING_NAME=hsmibot-g4-wait-1s
    STAGING_DOMAIN=200
    ;;
  *) exit 64 ;;
esac
[[ "$STAGING_IMAGE_ID" =~ ^sha256:[0-9a-f]{64}$ ]]
STAGING_ROOT=/var/lib/robot-gateway-$STAGING_PROFILE
STAGING_MEDIA=/var/lib/robot-gateway-$STAGING_PROFILE-media
STAGING_SECRETS=/etc/robot-ops/$STAGING_PROFILE
STAGING_CIDFILE=$STAGING_ROOT/gateway.cid
[[ ! -e "$STAGING_CIDFILE" && ! -L "$STAGING_CIDFILE" ]]
RUN_ID=$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["run_id"])' "$STAGING_SECRETS/authorization.json")
[[ "$RUN_ID" =~ ^[A-Za-z0-9_-]{1,64}$ ]]
EVIDENCE=$STAGING_ROOT/evidence/$RUN_ID
mkdir -m 0700 "$EVIDENCE"
git rev-parse HEAD > "$EVIDENCE/source-revision.txt"
git status --short > "$EVIDENCE/worktree.txt"
sha256sum ops/container/gateway-entrypoint.sh docker/robot-gateway.Dockerfile 'tructure"' > "$EVIDENCE/invariants.sha256"
sha256sum "$STAGING_SECRETS/gateway.yaml" "$STAGING_SECRETS/authorization.json" "$STAGING_SECRETS/ca.pem" > "$EVIDENCE/config-trust.sha256"
docker --host unix:///var/run/docker.sock image inspect \
  --format '{{.Id}} {{.Os}}/{{.Architecture}} {{json .Config.Entrypoint}} {{json .Config.Cmd}} {{json .Config.Labels}} {{json .RootFS.Layers}}' \
  "$STAGING_IMAGE_ID" > "$EVIDENCE/image.txt"
docker --host unix:///var/run/docker.sock ps -a --no-trunc \
  --format '{{.ID}} {{.Names}} {{.Image}} {{.Status}}' > "$EVIDENCE/containers-before.txt"
ps -eo pid,comm > "$EVIDENCE/processes-before.txt"
cat /proc/meminfo > "$EVIDENCE/memory-before.txt"
```

Do not print/copy/hash bearer tokens or private keys into evidence. Authorization
files contain intent, not token values; this runbook records their hashes only.
Do not proceed if a different container already owns the proposed name, the
image/host source evidence differs from the reviewed manifest, or required inputs
are missing. No automatic pull, replacement, retry or cleanup is proposed.

## Explicit approved live run

The following exact command works for either selection above. It validates
before constructing runtime objects and writes the creator-owned full CID. An
invalid G4 artifact is rejected before the supervised child can be launched.

```bash
docker --host unix:///var/run/docker.sock run --detach \
  --name "$STAGING_NAME" --cidfile "$STAGING_CIDFILE" \
  --pull=never --restart=no --stop-signal=SIGTERM --stop-timeout=20 \
  --user 1000:1000 --network=host --ipc=private \
  --read-only --tmpfs /tmp:rw,nosuid,nodev,size=64m \
  --cap-drop=ALL --security-opt=no-new-privileges \
  --cpus=0.5 --pids-limit=128 \
  --log-driver=json-file --log-opt=max-size=5m --log-opt=max-file=2 \
  --env ROS_DOMAIN_ID="$STAGING_DOMAIN" --env RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  --env ROS_LOCALHOST_ONLY=1 --env ROS_HOME=/tmp/ros \
  --mount "type=bind,source=$STAGING_SECRETS,target=$STAGING_SECRETS,readonly" \
  --mount "type=bind,source=$STAGING_ROOT,target=$STAGING_ROOT" \
  --mount "type=bind,source=$STAGING_MEDIA,target=$STAGING_MEDIA,readonly" \
  --entrypoint /opt/robot-gateway/staging/gateway-staging-entrypoint.sh \
  "$STAGING_IMAGE_ID" --run \
  --authorization "$STAGING_SECRETS/authorization.json" \
  --config "$STAGING_SECRETS/gateway.yaml" \
  --state-mount "$STAGING_ROOT" --media-mount "$STAGING_MEDIA"
STAGING_CID=$(cat "$STAGING_CIDFILE")
[[ "$STAGING_CID" =~ ^[0-9a-f]{64}$ ]]
docker --host unix:///var/run/docker.sock inspect \
  --format '{{.Id}} {{.Image}} {{.State.Status}} {{.RestartCount}} {{.HostConfig.RestartPolicy.Name}} {{json .Mounts}}' \
  "$STAGING_CID" > "$EVIDENCE/container-started.txt"
docker --host unix:///var/run/docker.sock top "$STAGING_CID" -eo pid,comm > "$EVIDENCE/container-processes.txt"
docker --host unix:///var/run/docker.sock logs --timestamps "$STAGING_CID" > "$EVIDENCE/runtime-initial.log" 2>&1
```

For G1, review ONLINE negotiation and backend `commands_ready=false`; do not
dispatch anything. For G4, require the matching `g4_agent_readiness` true transition, current ONLINE
session, and fresh Backend-observed `commands_ready=true` heartbeat for that
session. Local proof refreshes each executor iteration; the log records only
transitions. The separately approved wait-probe already authorizes its one
automatic dispatch after resume/readiness; there is no second manual dispatch.
The Backend must send only that one CONDITION/WAIT request with
integer duration 1, optionally the existing reason enum. Do not send cancel,
another ID, ROS CLI requests or a manual fake publisher. Observe actual correlated
SUCCEEDED output and backend durable ACK; no retry if delivery is uncertain.

The read-only Backend snapshot now verifies the staging trigger
`POST /api/houses/1/robot-realtime/wait-probe` with `{"workflowId":1}`.
Use the exact approved procedure in the build verification report. Backend
receipt/history export remains an operator workflow; do not inject WSS messages. Record its
sanitized hello/resume, heartbeat, dispatch/ACK, correlated result and result ACK
evidence without bearer headers. Local G4 readiness is explicit even though the
unchanged wire schema requires `agent_readiness=UNKNOWN`.

## Stop only the enrolled container and collect final evidence

Use this on success, failure, readiness loss, unexpected peer, resource breach or
at the end of the approved window. Automatic expiry is additional containment.
Do not infer child shutdown from a disconnected terminal.

```bash
STAGING_CID=$(cat "$STAGING_CIDFILE")
[[ "$STAGING_CID" =~ ^[0-9a-f]{64}$ ]]
docker --host unix:///var/run/docker.sock stop --time 20 "$STAGING_CID"
[[ $(docker --host unix:///var/run/docker.sock inspect --format '{{.State.Running}}' "$STAGING_CID") == false ]]
docker --host unix:///var/run/docker.sock inspect \
  --format '{{.Id}} {{.State.Status}} {{.State.ExitCode}} {{.State.StartedAt}} {{.State.FinishedAt}} {{.RestartCount}} {{.HostConfig.RestartPolicy.Name}}' \
  "$STAGING_CID" > "$EVIDENCE/container-stopped.txt"
docker --host unix:///var/run/docker.sock logs --timestamps "$STAGING_CID" > "$EVIDENCE/runtime-final.log" 2>&1
docker --host unix:///var/run/docker.sock ps -a --no-trunc \
  --format '{{.ID}} {{.Names}} {{.Image}} {{.Status}}' > "$EVIDENCE/containers-after.txt"
ps -eo pid,comm > "$EVIDENCE/processes-after.txt"
cat /proc/meminfo > "$EVIDENCE/memory-after.txt"
tar --create --preserve-permissions --file "$EVIDENCE/state.tar" --directory "$STAGING_ROOT" state
mkdir -m 0700 "$EVIDENCE/state-copy"
tar --extract --preserve-permissions --file "$EVIDENCE/state.tar" --directory "$EVIDENCE/state-copy"
python3 - "$EVIDENCE/state-copy/state/realtime.sqlite3" > "$EVIDENCE/journal-summary.json" <<'PY'
import json
from pathlib import Path
import sqlite3
import sys
path = Path(sys.argv[1]).resolve()
db = sqlite3.connect(path.as_uri() + '?mode=ro', uri=True)
db.row_factory = sqlite3.Row
try:
    db.execute('PRAGMA query_only=ON')
    commands = [dict(row) for row in db.execute('SELECT id,kind,workflow,step,state,error FROM inbox')]
    executions = [dict(row) for row in db.execute('SELECT * FROM executions')]
    results = [dict(row) for row in db.execute("SELECT id,correlation,seq,acked,payload FROM outbox WHERE kind='step.result'")]
    for row in results:
        row['payload'] = json.loads(row['payload'])
    claims = [dict(row) for row in db.execute("SELECT key,value FROM meta WHERE key IN ('g4_binding','g4_agent_used','stream','acked','seq')")]
    print(json.dumps(dict(commands=commands, executions=executions, results=results, metadata=claims), sort_keys=True))
finally:
    db.close()
PY
sha256sum 'tructure"' > "$EVIDENCE/untracked-after.sha256"
find "$EVIDENCE" -maxdepth 1 -type f ! -name SHA256SUMS -print0 | sort -z | xargs -0 sha256sum > "$EVIDENCE/SHA256SUMS"
```

If validation failed before DB creation, retain logs/CID and record the absent
state; do not initialize a journal just to produce evidence. If shutdown cannot
be confirmed, retain the container and escalate inspection before copying state.
The original SQLite/WAL/SHM/lock files are archived after confirmed stop; any
SQLite reading/recovery touches only the evidence copy. Do not delete originals.

G1 acceptance requires no execution rows or command publication, and backend
false command readiness. G4 acceptance requires one Gateway execution record,
one matching durable Agent claim, one correlated SUCCEEDED WAIT result with
integer duration 1 and correct IDs, and a backend-acked reliable result. An ACK
at dispatch means persisted admission, not Agent completion. A claim without a
successful result is uncertain/failure evidence, never permission to retry.
Review backend evidence and actual shutdown/resource behavior separately; the
summary script deliberately does not declare E2E PASS.

## Operational and source rollback

After the stop/evidence block, revoke local staging launch authorization while
retaining its bytes, container, state, CID and image. Revoke the scoped backend
token through the reviewed backend operator workflow as applicable.

```bash
[[ $(docker --host unix:///var/run/docker.sock inspect --format '{{.State.Running}}' "$STAGING_CID") == false ]]
sudo chmod 000 "$STAGING_SECRETS/authorization.json"
docker --host unix:///var/run/docker.sock inspect \
  --format '{{.Id}} {{.State.Status}} {{.HostConfig.RestartPolicy.Name}}' "$STAGING_CID"
```

This returns to no staging runtime. It does not activate production or G1 as a
fallback, delete/recreate SQLite, remove containers, retag images or enable
autostart. Starting G1 after G4 requires a fresh separately approved G1 window
and the G1 private files/state above; its commands flag remains false.

If source rollback is separately requested after runtime is stopped, use a
reviewed revert commit on a clean branch, preserving `tructure"`. Set
`G4_REVIEWED_COMMIT` to the final recorded G4 commit hash; the recorded G1 commit
is `c397a1a`. Do not reset/clean the workspace or revert a running deployment.

```bash
[[ "$G4_REVIEWED_COMMIT" =~ ^[0-9a-f]{40}$ ]]
git show --stat "$G4_REVIEWED_COMMIT"
git revert --no-edit "$G4_REVIEWED_COMMIT"
# Only if removal of G1 is separately requested after reverting G4:
git revert --no-edit c397a1a
```
