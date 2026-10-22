# G1/G4 native ARM64 build verification — 2026-10-22

G4 live update: the old image's authorization grammar rejected the Backend's
prefixed runtime IDs. Use the corrected image and
[final Mac/Pi one-shot procedure](g4-final-one-shot.md). Earlier G4 compatibility
statements below missed that boundary and do not authorize a live attempt.


Both staging images were built on the Pi from committed revision
`f1abe7d6371221fe212743e64e915d3e234aa911` and verified without starting Gateway,
ROS, Agent, WSS, or hardware. Live execution remains separately authorized.

| Profile | Distinct local tag | Immutable Docker image ID |
| --- | --- | --- |
| G1_CONNECT_ONLY | `gfa26se22-hsmibot-gateway:g1-staging-f1abe7d63712` | `sha256:2b5e5ae2e5438742f87468153e3b8f933456814321c3f218b6494b4cfbf5eeb5` |
| G4_WAIT_1S_ONLY | `gfa26se22-hsmibot-gateway:g4-staging-f1abe7d63712` | `sha256:854c4f58c3a3a7f8424fbf30e6c4f7ca857851826a4e632d72376c87233d7f93` |

The image IDs identify OCI indexes containing native `linux/arm64` images and
build provenance. Configuration digests and platform manifest digests differ
from these IDs; see the recorded Buildx metadata. Always run by the full ID.

## Root cause and correction

The original `gateway-build.sh` intentionally had no successful preflight or
build path. After local image, builder and store checks it unconditionally
returned exit 2, `BUILDER_LOCAL_ONLY_UNPROVEN`. Neither local image inspection,
`--pull=false`, nor `--network=none` prohibits registry resolution of `FROM`.
The original production path also targets the Humble base, not the already
verified Gateway artifact needed by these staging recipes.

The staging-only extension keeps all original production gates and defaults.
It inspects the independently pinned local Gateway parent
`gfa26se22-hsmibot-gateway@sha256:78e30d9e5155fefd30c0a6d111b4c4764f282cdb55653fcea7eee7a08a8b4e31`,
exports it with `docker image save`, and hashes its OCI manifest, config and
entire layer graph. The approved parent ID in this Docker 29/containerd store is
its **manifest digest**, not its config digest. An initial verifier assumption
about that identity failed closed and was corrected against actual daemon and
archive metadata (`f1abe7d`, following resolver commit `6352aed`).

Buildx receives that exact local OCI digest as a named context replacing the
original pinned `FROM`. BuildKit source policy denies Docker image, image blob,
HTTP, HTTPS and Git sources, including external frontend image resolution. A
real negative build must fail with `denied by policy` before the actual build.
`RUN` separately has `--network=none`. No pull, pip/apt installation, registry,
mutable parent fallback, safety mock, production retag, or production container
mutation is used. Source comes only from `git archive HEAD`; dirty tracked
sources and existing output tags are refused. Temporary OCI blobs are removed.
The production build path remains fail-closed.

This uses Docker's documented [OCI named contexts](https://docs.docker.com/reference/cli/docker/buildx/build/#build-context)
and [BuildKit source policy](https://docs.docker.com/build/building/variables/#experimental_buildkit_source_policy).
No Mac fallback/import is needed: the native Pi builds and local loads succeeded.

Rebuild command, from a clean committed repository, with a NEW evidence directory
and a revision whose automatically generated output tag does not already exist:

```bash
bash ops/container/gateway-build.sh --build-staging \
  --base-image gfa26se22-hsmibot-gateway@sha256:78e30d9e5155fefd30c0a6d111b4c4764f282cdb55653fcea7eee7a08a8b4e31 \
  --approved-image-id sha256:78e30d9e5155fefd30c0a6d111b4c4764f282cdb55653fcea7eee7a08a8b4e31 \
  --builder default --profile g1 --evidence-dir /tmp/NEW-g1-build-evidence
# Repeat with --profile g4 and a distinct new evidence directory.
# --preflight-staging performs graph/policy/recipe checks without exporting an image.
```

## Verification evidence

Raw evidence: `/tmp/g1-g4-build-20261022/`. Successful build records are
`g1-attempt2/` and `g4/`, including local parent digest, source policy, negative
policy test, full build log, Buildx provenance/metadata and inspected image IDs.
Earlier `g1/` and `g1-debug/` are failed-closed identity-verifier attempts.
The previous session's `/tmp/g1-g4-build-prep-ec98187-3nx3fnnu/REPORT.md` no longer
existed; it was not used as evidence. Persisted, sanitized evidence is in
[g1-g4-build-evidence-2026-10-22.json](g1-g4-build-evidence-2026-10-22.json).

Both images passed native AArch64 Python **3.10.12** import checks, the real
unchanged production `check_runtime()` guard, and exact pinned versions:
`websockets 16.1.1`, `jsonschema 4.25.1`, `attrs 26.1.0`,
`jsonschema-specifications 2025.9.1`, `referencing 0.37.0`, `rpds-py 0.30.0`,
`typing_extensions 4.16.0`. Imported dependencies resolve inside the isolated
venv; installed Gateway imports resolve inside the image overlay. G4's installed
Gateway Python/schema files match the committed sources by SHA-256. Its ten
Agent Python files match the exact reviewed import closure; optional adapters
and the normal Agent node are absent from that closure and its imported modules.
Staging/Agent files are root-owned and immutable to UID 1000.

The images retain the production parent's full layer prefix, UID `ubuntu`,
guarded ENTRYPOINT and inert `--help` CMD. G1 supports G1/SB02C explicitly; its
legacy profile label remains SB02C_WAIT_ONLY. G4 has its separate G4 label.
Disposable verification containers used `--network=none`, read-only roots,
UID 1000, no capabilities/devices, and import-only Python. No `rclpy.init`, node,
executor, adapter, Store or transport was constructed. Production launcher,
production Dockerfile and untracked `tructure"` hashes are unchanged. Existing
six containers remain stopped and unchanged; only human-readable elapsed times
in `docker ps` changed. No temporary OCI directory remains.

Offline regression: **410 tests PASS on host Python 3.13 and all 410 PASS on
native ARM64 Python 3.10 in the G4 image** (408 existing plus two resolver checks).
An earlier targeted run also passed 136 profile/deployment/WAIT-only tests.
The full target run uses the same offline test sources mounted read-only, an
explicit public CA fixture (`SSL_CERT_FILE=/test-ca.pem`), no network and no
runtime constructors. Earlier target attempts exposed test-harness portability
issues: Python 3.10 pathlib caches I/O functions beyond the existing os/io mocks,
and a synthetic 10 ms fake-peer deadline raced native schema validation. The
final test-only changes intercept those cached writes too and give fake peers a
bounded one-second deadline; runtime/build gates are unchanged. The real staging
runtime always requires its reviewed explicit CA, independent of system default
CA discovery. Image runtime source revision remains `f1abe7d63712`; the later
commit contains test-harness and handover evidence only.

## Backend G2/G4 offline comparison

The private snapshot arrived as `/tmp/hsmibot-be-g4-review.tar.gz` and was safely
expanded to `/tmp/hsmibot-be-g4-review/` without changing its source. Archive
SHA-256: `8f6af229eb9ce36b2a59253eb5883db3249f1b8a9afef626da7708b03ee03ba8`.
The supplied identity is HEAD `7e26be2`, including
`a8c333933617f750c965b81979db8d6817f6b934`. This is a selected source snapshot,
without Git history or a full Java build, so ancestry and Spring test execution
cannot be independently attested here. Its protocol schema is byte-for-byte
identical to the actual Gateway schema (SHA-256
`7dfbed4e0e80d2b2584696f8498e47b41d11d2bc4d7a8d19b693a6d262c3f33b`). All three
provided wire fixtures validate with the real Gateway validator.

| Contract | Reviewed actual behavior |
| --- | --- |
| TLS/auth/session | Exact WSS path `/api/v1/robot/realtime`, `hsmibot.gateway.v1`, Bearer header, no Origin; Backend binds wire `hsmibot` to DB robot `1`. Gateway verifies CA/hostname, refuses redirects/proxy and checks hello/resume correlations. |
| Arming | Backend latches `allow_new_steps` on a fresh resume only. Staging requires profile plus all three flags and a matching unexpired one-shot probe. Fresh heartbeat must be ONLINE, commands_ready true, UNKNOWN Agent readiness, storage_fault false. Production stays unarmed. |
| Dispatch | Stable `GatewayCommand.commandKey` becomes envelope message_id. Correlation/stream/seq are null; active session and UTC deadline required. Payload IDs are `workflow-run:<runId>` and `step-run:<stepRunId>` strings. Backend sends five-second wire TTL. |
| Dispatch ACK | Gateway commits SQLite WAL/FULL admission, then sends PERSISTED with acked_message_id and correlation_id equal to dispatch ID, plus command_state. Backend durably records/deduplicates it; admission ACK is not completion. |
| command.status | Reliable event has its own stable ID/stream/sequence; correlation_id and payload.command_id match dispatch. Gateway inbox states remain distinct from StepRun states; agent_acceptance stays UNKNOWN. Terminal status changes are not inferred from an ACK. |
| step.result | Reliable event correlates dispatch and the same runtime IDs, with status, object output, nullable error. Actual WAIT output is action WAIT, integer duration_seconds 1, reason DELAY by default. Backend accepts object output; example elapsed_seconds is not a mandatory output shape. |
| Durable ACK | Backend receipt, message, workflow effects and contiguous stream cursor commit within TransactionTemplate before the handler sends PERSISTED with event ID, stream and seq. Gateway checks correlation, ID, stream and seq before committing its outbox ACK cursor. Replays retain effects once; conflicts fail closed. |
| Uncertainty | Claimed commands are not blindly resent. No step.cancel is issued by this Backend contract; G4 rejects all cancel admission. Failure, expiry, stale session or missing ACK requires reconciliation, never an automatic second execution. |

G4 Gateway and Agent independently require exact CONDITION/WAIT, integer 1,
scoped runtime IDs, no extra payload fields, and params containing only duration
plus optional known reason. Backend's trigger is stricter: params exactly
`{"duration_seconds":1}` and a 2–30 second step timeout. The supplied fixture's
10-second timeout passes. Its house/robot/workflow/task-step IDs are definition
IDs `1`; they do **not** provide the wire runtime IDs.

G4's sole Agent entry is `robot_agent.wait_only_test_node` through the supervised
G4 bundle. It creates the existing request pipeline, registry, dispatcher and
WAIT handler only. CONDITION/WAIT sleeps; it constructs no motor, navigation,
camera, sensor or hardware adapter. DDS uses localhost-only Fast DDS, domain 200
(G1: 199), one executor and exactly the two expected node names/endpoints. Any
missing/extra peer disarms local proof, which expires after one second. G1 has
commands disabled and no Agent. Wire Agent readiness remains UNKNOWN, and
Backend staging COMMANDS_READY is never represented as production FULL_READY.
Actual DDS discovery and live readiness are not claimed from imports or mocks.

## Exact future live preparation

**Commands below and in the linked runbook are proposals only. Do not execute
without separate explicit approval of startup and the one-shot dispatch.**

Endpoint: `wss://thanhnhs-macbook-pro.tailefcec3.ts.net/api/v1/robot/realtime`.
Use the committed G1/G4 YAML examples unchanged. Provision separate UID-1000
0700 state roots and disjoint media mounts as specified in
[the runbook](staging-g1-g4-runbook.md); private config/auth/token files are 0600.
Use existing securely provisioned robot token and matching public CA files;
never print, copy into evidence, or commit credentials. No token was accessed
by this task. Prepare storage, images, CA trust, file ownership, resource/peer
inventory and immutable evidence **before** the one-shot trigger. Leave the new
`authorization.json` absent for the exclusive-create generator below; reconcile
and archive any previous authorization before consuming a new probe. Later
documentation commits do not change image source revision `f1abe7d63712`.

Verified Backend property values (apply through its existing reviewed launcher;
its secrets and artifact launch configuration are outside this snapshot):

```text
spring.profiles.active=staging
app.robot.realtime.enabled=true
app.robot.realtime.wire-id=hsmibot
app.robot.realtime.db-robot-id=1
app.robot.realtime.require-tls=true
app.robot.realtime.heartbeat-seconds=2
app.robot.realtime.presence-seconds=7
```

For G1, set `allow-new-steps=false`, `staging-wait-test-enabled=false` under
`app.robot.realtime`. For G4 only, set both true along with enabled=true; retain
existing protected token-sha256/token-expires-at configuration. Verify the TLS
terminator forwards secure-request identity correctly. These are actual Spring
property names; the partial snapshot lacks deployment YAML to attest environment
variable aliases. Do not relax TLS/auth or production dispatch gates.

After explicit live approval, use the existing authenticated ACTIVE House OWNER
operator flow once. If an existing private curl configuration supplies that
authentication, the source-verified trigger is:

```bash
# Existing file supplies OWNER authentication; do not put a token on the command line.
: "${BACKEND_OWNER_CURL_CONFIG:?Existing approved private curl config required}"
umask 077
curl --config "$BACKEND_OWNER_CURL_CONFIG" --cacert /etc/robot-ops/g4/ca.pem \
  --proto '=https' --fail --silent --show-error --max-time 5 \
  --request POST --header 'Content-Type: application/json' \
  --data '{"workflowId":1}' \
  --output /tmp/g4-approved-probe-response.json \
  https://thanhnhs-macbook-pro.tailefcec3.ts.net/api/houses/1/robot-realtime/wait-probe
# NO retry flag, redirect following, WSS injection, polling or second trigger.
```

Controller mapping is verified; reverse-proxy exposure of the REST path is still
a live deployment prerequisite. The owner flow is separate from robot WSS auth.
The response contains the newly created `data.runId` and
`data.tasks[0].steps[0].stepRunId`. Immediately generate authorization on the Pi
using those actual IDs; this command reads no token:

```bash
STAGING_PROFILE=g4  # g1 for the separately approved connect-only window
python3 - "$STAGING_PROFILE" <<'PY'
from datetime import datetime, timedelta, timezone
import hashlib, json, os
from pathlib import Path
import sys, uuid
profile = sys.argv[1]
assert profile in ('g1', 'g4')
root = Path('/etc/robot-ops') / profile
example = Path('ops/config') / ('g1-connect-only-authorization.json.example' if profile == 'g1' else 'g4-wait-1s-authorization.json.example')
auth = json.loads(example.read_text())
auth['run_id'] = profile + '_' + uuid.uuid4().hex
config = (root / 'gateway.yaml').read_bytes()
auth['config_sha256'] = hashlib.sha256(config).hexdigest()
auth['expires_at'] = (datetime.now(timezone.utc) + timedelta(minutes=10)).isoformat().replace('+00:00','Z')
if profile == 'g4':
    response = json.loads(Path('/tmp/g4-approved-probe-response.json').read_text())['data']
    assert response['workflowId'] == 1 and response['robotId'] == 1 and response['status'] == 'RUNNING'
    assert len(response['tasks']) == 1 and len(response['tasks'][0]['steps']) == 1
    step = response['tasks'][0]['steps'][0]
    assert step['taskStepId'] == 1 and step['stepType'] == 'CONDITION' and step['action'] == 'WAIT'
    assert type(response['runId']) is int and response['runId'] > 0
    assert type(step['stepRunId']) is int and step['stepRunId'] > 0
    auth['workflow_id'] = 'workflow-run:' + str(response['runId'])
    auth['step_id'] = 'step-run:' + str(step['stepRunId'])
# Refuse overwriting another launch authorization. Run as the UID-1000 owner.
fd = os.open(root / 'authorization.json', os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW, 0o600)
with os.fdopen(fd, 'w') as stream:
    json.dump(auth, stream, indent=2)
    stream.write('\n')
PY
```

The probe starts its run and arms for **30 seconds after commit**; no runs exist
now. Complete the runbook's selection/evidence/start block immediately after
binding these IDs. The actual queued-command expiry may impose a tighter bound;
its full creation implementation is absent from this partial snapshot. Once
claimed, the five-second wire deadline includes Gateway admission and WAIT result
receipt. Timeout is failure/reconciliation, not permission to repeat the probe.

Use the exact runbook startup with the recorded full ID, explicit staging
entrypoint, dedicated mounts, domains and localhost DDS; restart=no, no devices,
no privileged mode, read-only root, no capabilities. G4 automatically becomes
eligible for its single Backend dispatch only after the armed resume and fresh
readiness heartbeat. Do not issue a second dispatch command. G1 must show ONLINE
with commands_ready=false and no execution rows.

Collect a bounded observation window after startup:

```bash
docker --host unix:///var/run/docker.sock inspect \
  --format '{{.State.Running}} {{.State.Status}} {{.State.ExitCode}}' "$STAGING_CID"
STAGING_LOG_EXIT=0
timeout --signal=TERM --kill-after=2s 20s \
  docker --host unix:///var/run/docker.sock logs --follow --since 20s --timestamps \
  "$STAGING_CID" > "$EVIDENCE/readiness-window.log" 2>&1 || STAGING_LOG_EXIT=$?
[[ "$STAGING_LOG_EXIT" == 0 || "$STAGING_LOG_EXIT" == 124 ]]
```

Then inspect the operator's Backend session/heartbeat evidence. Require current ONLINE,
the matching G4 local true transition, a fresh commands_ready=true heartbeat,
then one correlated SUCCEEDED WAIT result and Backend PERSISTED event ACK. A
connection alone or an old local true log is insufficient. At timeout/error,
stop with the runbook's `docker stop --time 20 "$STAGING_CID"`; do not loop/retry
startup. Supervisor expiry checks within one second, SIGINT grace 10 seconds,
then SIGKILL/reap up to 5 seconds. Confirm actual stopped state before archiving
state/WAL and checking durable claim/result/ACK evidence. The runbook provides
exact bounded shutdown, stopped-state evidence-copy queries and rollback by
revoking staging authorization while retaining images, containers and journals.
Production is not activated by rollback.

Remaining live prerequisites: real TLS/route and REST exposure, provisioned scoped
credentials/CA/ownership/storage, verified peer/resource inventory, fresh runtime
IDs from the one approved trigger, and explicit approval. The Pi has CPU/PID
controls but **no memory cgroup limit support**; its runbook does not claim a RAM
bound. No live WSS, ROS graph, dispatch, result, durable Backend effect or E2E
PASS is asserted by this offline preparation.
