# SB-02C: staging Gateway and one-WAIT Mock Backend

Starting HEAD `3799d25`, 2026-10-20. **GO for offline component preparation;
NO-GO for live MINIMAL or E2E.** The mock, staging launcher, image recipe and
invalid-until-filled configuration templates are implemented. No image was built,
no container/process was activated, no socket was opened, and no DB was initialized.
This supersedes the *proposal-only staging implementation* section of
[SB-02B](isolated-minimal-prep.md), without asserting deployment readiness.
robot-up/down remain fail-closed plans. FULL Backend-only motion remains BLOCKED;
its approval is not required for a separately proved isolated WAIT trial.

## Implemented protocol and acceptance

[Mock source](../../../ops/robot_ops/mock_backend.py),
[CLI](../../../scripts/mock-robot-backend),
[direct dependencies](../../../ops/requirements-mock-backend.txt).
The Mac is a TLS WebSocket **server**; the Pi Gateway makes the outbound WSS
connection. The operator supplies the full URL, explicit port/path, specific
private/loopback listening IP, certificate chain/key and private bearer token.
There is no invented HTTP Step API, polling endpoint, direct ROS publishing or
new wire field. The implementation imports the real Gateway protocol/schema and
token reader, without importing ROS/Agent/node constructors. The repository calls
this wire contract **PROPOSED hsmibot.gateway.v1**; compatibility with a production
Backend is not established by matching it.

| Exchange | Actual contract and implemented behavior |
|---|---|
| Upgrade | TLS, exact operator URL path, exactly one `Authorization: Bearer ...` header, constant-time token comparison, subprotocol `hsmibot.gateway.v1`. No plaintext/TLS-verification bypass. Reject bad auth/path and second connection. |
| Hello | `gateway.hello` -> `connection.established`, correlation_id = hello message_id; matching robot identity, fresh session ID, token expiry, heartbeat 10 s, presence timeout 40 s. Gateway's real identity/heartbeat checks remain active. |
| Resume | `session.resume` -> `resume.accepted`, correlation_id = resume message_id; exact outbox stream, cursor 0/replay 1, allow_new_steps true. **Require highest_created_seq=0, last_backend_acked_seq=0 and no unresolved commands.** Refuse existing/recovery streams. |
| Dispatch | After ONLINE/commands_ready, no storage fault, upload disabled and empty outbox: exactly one `step.dispatch`, fresh message_id/session, null correlation, expiry = timestamp + 5 s. Payload: workflow_id `sb02c-<run_id>`, step_id `wait-<run_id>`, type CONDITION, action WAIT, params `{duration_seconds: 1, reason: USER_INSPECTION}`. Integer 1 only. No cancel, retry, resend or second test case. |
| Command ACK | Gateway ACK payload `acked_message_id`, stage PERSISTED, command_state RECEIVED; envelope correlation_id matches dispatched message_id. This records a journal decision, not Agent acceptance/completion. |
| Events | Contiguous reliable stream seq; command.status references the command ID; step.result envelope correlation_id references that same command and payload workflow_id/step_id match. Require SUCCEEDED, error null and exact real WAIT output. Wrong session/robot/direction, sequence gap, rejection/uncertainty, failed/mismatched result fail closed. |
| Backend ACK | Actual supported stage is only PERSISTED. Fsync each received heartbeat/event JSONL record **before** sending its ACK. Reliable ACK also contains payload stream_id/seq and correlation_id = event message_id. Exact duplicate events are persisted and re-ACKed without advancing cursor; altered duplicates or a second distinct result fail. |
| Completion | Successful correlated result + command ACK + later commands_ready heartbeat with outbox_pending=0, after result ACK send. This is stronger than merely receiving a result; heartbeat agent_readiness remains UNKNOWN. stdout is one JSON PASS/FAIL, exit 0/2; private journal includes a final matching record. |

Evidence file: new exclusive mode-0600 JSONL in a pre-existing canonical,
same-UID mode-0700 local directory; fsync file and parent on creation, flush/fsync
every record, 2 MiB cap, 256 received-message cap. No SQLite or migrations.
`ack_durability=local_file_fsync_before_ack` describes that mechanism, not
replicated storage, power-loss guarantees beyond the chosen filesystem, business
commit or crash recovery. No token/header/private-key contents are recorded.
The mock does **not** implement restart/resume recovery. An existing evidence
file, nonempty Gateway stream or reconnect is refused. Preserve failed/uncertain
trial evidence; another attempt requires review, new run/evidence identity and
separately approved fresh *trial* state, never deletion/reset of production state.

Auth lifetime must exceed the total mock deadline by >60 s and be <=1 h from
configuration validation. Total deadline is 15..120 s (template 45 s), receive
deadline 15 s, send deadline 3 s, WSS open 5 s/close 2 s. Missing peer, disconnect,
protocol/auth failure or persistence error yields FAIL. These are bounded test
policies, not a new robot lifecycle manager. The real Gateway's existing WSS
backoff remains; it never gets a second mock session/command in this trial.

## Separate staging artifact and configuration

[Staging recipe](../../../docker/robot-gateway-staging.Dockerfile),
[shell entrypoint](../../../ops/container/gateway-staging-entrypoint.sh),
[policy](../../../ops/container/gateway_staging.py).
The new image extends the existing real Gateway image; it adds only staging
policy/launcher files. It inherits the original guarded production ENTRYPOINT
and --help CMD, real installed Gateway, seven dependency pins and ARM64 runtime.
Staging selection is explicit in the reviewed deployment manifest. No direct
Python launch bypass is offered. Production source, YAML, Dockerfile and all five
disabled-feature restrictions are unchanged.

The staging launcher SHA256-pins the exact reviewed production launcher
`7268f7c0a781bb35d330ee95862cada44d4f8d4a8fde1af6be04e79fe0c797a7`,
loads its definitions under a non-main module name, and reuses check_runtime,
canonical/bounded file reads, closed YAML parser and complete mount/UID/filesystem
checks. It neither calls nor overrides production validate_config/main. A changed
in-image launcher is rejected. The separate staging validator requires:

- Explicit realtime_enabled/commands_enabled true; upload/map/catalog false,
  inactive upload/map fields empty. Real Config validation still runs.
- Operator WSS endpoint, private token, **explicit CA file**; real bearer reader
  and TLS trust validation. Existing transport still verifies hostname, rejects
  redirects/proxies and checks pinned dependencies. No system-trust ambiguity.
- Read-only-mounted, same-UID, single-link config/authorization, no symlinks or
  group/world write. Authorization binds exact config bytes SHA256, robot ID,
  endpoint, unique run ID, expiry (60 s..1 h), explicit domain 1..232, RMW and
  DDS-isolation review. Environment must match domain/RMW and ROS_LOCALHOST_ONLY=0.
- TTL <=10 s, skew <=2 s, heartbeat/ACK/connect <=10 s, close <=5 s. Templates
  select TTL 5, skew 2, heartbeat 2, ACK 3, connect 5, close 2, backoff 1..2 s.
- Dedicated disjoint state/media mounts, UID1000, state0700, media not group/world
  writable, supported ext4/xfs/btrfs backing; pinned production storage validator
  still rejects aliases/nested mounts/overlay/tmpfs state. Proposed Gateway media
  bind is RO; state is RW. Validation does not initialize a DB.

--verify performs read-only validation and reports NOT_STARTED; it cannot prove
DDS/Backend readiness. --run seals the validated mapping into a memfd and execs
the same real Gateway console with that FD. Real session/command TTL, durable
inbox/outbox and final ROS publication gate are unchanged. The staging launcher
does not narrow Gateway's general command allowlist: enforcement for this trial
is the one-case mock plus the separately attested WAIT-only Agent and DDS peer
boundary. A writable approval file is not cryptographic approval or isolation.
Launch-file expiry is checked at launch; the matching mock token expiry and
creator-owned hard runtime deadline must bound the entire trial.

Templates (deliberately fail validation until privately filled/reviewed):

- [Gateway YAML](../../../ops/config/staging-gateway.yaml.example)
- [Staging authorization](../../../ops/config/staging-authorization.json.example)
- [Mock JSON](../../../ops/config/mock-backend.json.example)

Use the same operator robot ID, run ID (`[A-Za-z0-9_-]{1,64}`), endpoint and UTC
expiry across the files. Gateway YAML hash is computed after final private edits.
Token files on both machines must contain the same separately scoped staging
secret, owned by the effective user, mode0600, regular/single-link/no symlink,
and mounted RO on Pi. Mac TLS key has the same private-file constraints. Certificate
SAN must match URL hostname; Pi must trust its CA; operator verifies clock skew
<=2 s. Do not commit these private files. Template approval booleans express
required operator intent; copying them does not supply missing live approvals.

Artifact identity plan: new distinct tag
`gfa26se22-hsmibot-gateway:sb02c-wait-staging-<reviewed-short-commit>`, labels
profile SB02C_WAIT_ONLY and exact reviewed 40-hex source revision. No new image
ID/digest exists in this task. The recipe requires the proposed parent reference
`gfa26se22-hsmibot-gateway@sha256:78e30d9e5155fefd30c0a6d111b4c4764f282cdb55653fcea7eee7a08a8b4e31`.
**BLOCKED:** the historical Pi .Id/manifest record is not evidence this reference
is a resolvable, locally available RepoDigest on Mac. Verify actual RepoDigests
membership and local-only resolver behavior before any build. Index/config/
manifest/archive digests remain distinct. If this exact parent reference cannot
be attested/resolved locally, stop for a separately reviewed artifact recipe;
no mutable-tag fallback, pull or gateway-build.sh guard bypass is approved.
The inherited installed Gateway source must also match the reviewed node,
protocol/schema/session/store/bridge/config/token-reader source. Labels/tag
presence alone do not attest that mapping or grant command authority.

## Remaining gates before any live MINIMAL session

| Gate | Status / smallest evidence or action still required |
|---|---|
| Mock and staging source | **VERIFIED offline**: real schema/session negotiation, strict WAIT/correlation, ACK/persistence decisions and fake-peer adapter tests. **UNVERIFIED** on Mac WSS/TLS and target Python3.10/ARM64. |
| Artifact | **BLOCKED**: approve resolver-safe separate build/export/import; attest parent/source/new full image IDs, ordered layers, launch hashes, platform/user/labels/entrypoint. Preserve original production tag/image. Enroll exact new container manifest/ID with restart=no, no autostart. No artifact built here. |
| Agent install | **BLOCKED**: source-only WAIT console must be built into a separate approved overlay and installed/source/module hashes checked; no normal Agent/adapters or robot bringup. Verify test console mapping, Python/import closure and no optional hardware adapters. |
| Ownership/legacy | **BLOCKED**: freshly inspect exact ROS/legacy IDs and processes; approve dormant exact-ID hsmibot-ros exclusion and separate Gateway enrollment. Start counts zero; post-start exactly one test Agent and Gateway. No adoption/signaling of external processes; no normal Agent/actuator peers. |
| DDS/network | **BLOCKED**: approve domain/RMW/interfaces/discovery/private-IPC/SHM or UDP configuration, enroll every peer and prove request/result matches. Domain alone is not authentication. No actuator receiver, alternate publisher, production Backend or production robot may share the trial boundary. Hostnet is only a proposed manifest choice. |
| State/init/migration | **BLOCKED**: approve dedicated per-trial persistent state path, mounts, UID/modes, capacity/backup/restore, DB creation and recovery. Gateway always initializes queue.sqlite3/WAL/schema, potentially source_path migration, before worker.lock; realtime adds realtime.sqlite3/WAL/lock/recovery. Fresh trial schema only; existing/unresolved stream is refused by mock. No migration executed here. |
| Resources | **UNVERIFIED/BLOCKED**: fresh MemAvailable/swap/CPU/PID/thermal/storage evidence and budgets. Pi previously lacks memory cgroup; CPU/PID controls cannot enforce RAM. Explicit short uncapped-memory trial risk approval or proved working cap required; no boot change. Queue caps are not a total RSS bound. |
| Bounded cleanup | **BLOCKED**: approve/test GNU timeout availability and creator-owned process/group/container identity, SIGINT grace and hard escalation; verify no descendant escape. Agent/Gateway joins have no intrinsic hard bound. Docker exec client exit/SSH disconnect does not prove child exit. Preserve DB/WAL and uncertain evidence on failure; no automatic restart/retry/reset. |
| WSS test authorization | **BLOCKED**: approve Mac bind/URL/path/port/SAN/CA/token/expiry, Pi reachability without firewall changes, fresh durable evidence directory, exact one WAIT and independent E2E window. Verify filesystem fsync support. No production request or Backend E2E claim. |

## Future commands and checkpoints — review only; NOT EXECUTED

All activation/install/build/storage commands below require separate explicit
authorization and a concrete reviewed manifest. Variables are operator inputs,
not repository defaults. Undefined values are blockers. Do not copy commands
until the gates above pass. No new live executor was added to robot-up.

**HOST / Pi, safe preflight in that future session** (selected metadata, no secret dumps):

```bash
cd /home/hsmibot/GFA26SE22-HSMIBot
git rev-parse HEAD
git status --short
docker --host unix:///var/run/docker.sock ps -a --no-trunc
docker --host unix:///var/run/docker.sock inspect --format '{{.Id}} {{.State.Status}} {{.State.StartedAt}} {{.State.FinishedAt}} {{.RestartCount}} {{.HostConfig.RestartPolicy.Name}}' "$ROS_ID" "$LEGACY_ID"
docker --host unix:///var/run/docker.sock image inspect --format '{{.Id}} {{json .RepoDigests}} {{.Os}}/{{.Architecture}} {{json .Config.Entrypoint}} {{json .Config.Cmd}}' "$STAGING_IMAGE_ID"
cat /proc/sys/kernel/random/boot_id
cat /proc/meminfo
cat /proc/loadavg
cat /sys/fs/cgroup/cgroup.controllers
docker --host unix:///var/run/docker.sock info --format '{{.MemoryLimit}} {{.SwapLimit}} {{.NCPU}} {{.MemTotal}}'
```

Record before/after full IDs, states, timestamps, restart counts, peer/process
inventory and untracked-file hash. Current stopped/running state is not inferred
from the historical baseline. Pre-agree measured headroom/CPU/PID limits, monitor
every 2 s, abort on budget breach or unexpected peer. No change to memory cgroup,
boot/network/legacy policy. Do not infer readiness from an image or sleep process.

**MAC, separately authorized dependency preparation/build**:

```bash
python3 -m venv "$MOCK_VENV"
"$MOCK_VENV/bin/python" -m pip install -r ops/requirements-mock-backend.txt
docker image inspect --format '{{.Id}} {{json .RepoDigests}} {{json .RootFS.Layers}}' "$APPROVED_PARENT_REFERENCE"
# Only after exact parent RepoDigest/local resolver and build authorization pass:
docker build --network=none --platform linux/arm64 \
  --file docker/robot-gateway-staging.Dockerfile \
  --build-arg GATEWAY_PRODUCTION_IMAGE="$APPROVED_PARENT_REFERENCE" \
  --build-arg STAGING_SOURCE_REVISION="$REVIEWED_SB02C_COMMIT" \
  --tag "$NEW_STAGING_TAG" .
```

--network=none does not isolate FROM resolution. This is a conditional future
recipe, not a resolution of the existing build gate. Review archive/layer/config/
manifest/source mapping, authorize separate delivery/import/enrollment, then
use immutable new IDs. No build/export/import/retag was performed here.

**Checkpoint 1: authorize the bounded ROS transport and isolated package install.**
HOST starts only freshly enrolled ROS_ID (sleep infinity); existing legacy stays
excluded. Its existing privileged configuration is not a hardware-isolation proof.
An explicitly authorized HOST transport command is
`docker --host unix:///var/run/docker.sock start "$ROS_ID"`.
For a maintenance shell the future transport is
`docker --host unix:///var/run/docker.sock exec --interactive --user ubuntu "$ROS_ID" /usr/bin/env -i HOME=/home/ubuntu PATH=/usr/bin:/bin LANG=C.UTF-8 PYTHONDONTWRITEBYTECODE=1 /bin/bash --noprofile --norc`.
This command is not itself a child ownership/stop mechanism.

**ROS CONTAINER**, after source-mount/revision/UID review, no Agent execution:

```bash
source /opt/ros/humble/setup.bash
cd /home/ubuntu/ros2_ws
timeout 120s colcon --log-base "$APPROVED_OVERLAY/log" build \
  --base-paths /home/ubuntu/ros2_ws/src --packages-select robot_agent \
  --build-base "$APPROVED_OVERLAY/build" --install-base "$APPROVED_OVERLAY/install"
source "$APPROVED_OVERLAY/install/local_setup.bash"
ros2 pkg executables robot_agent
python3 -B -c 'from importlib.metadata import distribution; print([(e.name,e.value) for e in distribution("robot-agent").entry_points if e.group=="console_scripts"])'
```

Expected: isolated console maps to robot_agent.wait_only_test_node:main, normal
console unchanged; installed test/pipeline/isolated_wait/models/CONDITION hashes
match reviewed source and resolve from this overlay. Inspect shebang/interpreter,
module search paths and clean import hooks without constructing a node. An
importable console alone does not prove no hardware or DDS isolation. No pip,
rosdep, full workspace build or dependency/network fallback. Abort build at 120 s;
preserve its separate overlay/logs for review, do not replace live install.

**Checkpoint 2: authorize state preparation, staging container manifest and
bounded source-attested WAIT-only Agent/Gateway processes.** Proposed dedicated
per-run HOST state directory -> `/home/ubuntu/share/robot_gateway/state` RW;
separate empty existing approved media -> `/home/ubuntu/ros2_ws/media` RO;
private config/auth/CA/token -> `/etc/robot-ops/staging/*` RO. Exact paths must be
reviewed before creation; UID1000, state0700, same-UID media without group/world
write, ext4/xfs/btrfs, sufficient free space. Approve initialization explicitly;
it is not rolled back by stopping. Mount no Docker socket, devices or broad share
into Gateway. Proposed Gateway: nonprivileged UID1000, cap-drop ALL, no-new-privileges,
read-only root, bounded writable /tmp and ROS_LOG_DIR therein, restart=no, CPU/PID
caps, private IPC; review actual DDS transport feasibility before selecting hostnet.
Container creation command remains manifest-dependent; no nonexistent helper is
presented as a ready owner/executor.

**ROS CONTAINER**, creator's dedicated foreground session after overlay sourcing
and explicit matching ROS_DOMAIN_ID/RMW_IMPLEMENTATION/ROS_LOCALHOST_ONLY=0:

```bash
timeout --signal=INT --kill-after=5s 120s \
  "$APPROVED_OVERLAY/install/robot_agent/lib/robot_agent/robot_agent_wait_only_test_node"
```

Verify console location against actual colcon layout before execution; if a merged
install was approved its path differs. Do not fall back to normal Agent/ros2 launch.
Record creator-owned timeout/child PID/start ticks/PGID/container/boot identity;
the timer must live **inside** the ROS container. No Nav2/controller/camera/sensor/
voice nodes are started. First readiness budget 15 s; leave at least 60 s overlap
for the later separately approved mock test.

**GATEWAY CONTAINER**, explicit staging entrypoint, first verification then a
separately approved timed foreground launch (HOST executor must use the enrolled
manifest/container ID and a clean environment):

```bash
/opt/robot-gateway/staging/gateway-staging-entrypoint.sh --verify \
  --authorization /etc/robot-ops/staging/authorization.json \
  --config /etc/robot-ops/staging/gateway.yaml \
  --state-mount /home/ubuntu/share/robot_gateway/state \
  --media-mount /home/ubuntu/ros2_ws/media
timeout --signal=INT --kill-after=5s 100s \
  /opt/robot-gateway/staging/gateway-staging-entrypoint.sh --run \
  --authorization /etc/robot-ops/staging/authorization.json \
  --config /etc/robot-ops/staging/gateway.yaml \
  --state-mount /home/ubuntu/share/robot_gateway/state \
  --media-mount /home/ubuntu/ros2_ws/media
```

The actual reviewed deployment selects staging explicitly; inherited default
ENTRYPOINT continues to be the production launcher. Verify that GNU timeout is
present and process-group escalation is creator-owned, including if PID1 is used.
No DB construction in --verify; --run writes approved trial DBs. While mock is
absent, expected Gateway state is CONNECTING/BACKOFF with commands disarmed.
Readiness budget 15 s for nodes/interfaces; failure -> no mock authorization.

**ROS CONTAINER, bounded diagnostic session**, same approved DDS environment:

```bash
timeout 5s ros2 node list --no-daemon
timeout 5s ros2 topic info /robot_agent/step_request --verbose --no-daemon
timeout 5s ros2 topic info /robot_agent/step_result --verbose --no-daemon
```

Confirm installed Humble CLI supports --no-daemon before these probes; no daemon
autostart workaround. Expected one request publisher (Gateway)/subscriber (test
Agent), one result publisher (test Agent)/subscriber (Gateway), compatible QoS,
only enrolled nodes/diagnostic participants and no hardware/actuator peer. Verify
cancel interfaces too if included in the peer manifest; do not publish requests
or cancel messages diagnostically. On mismatch, abort without a command.
HOST can use a bounded `docker --host unix:///var/run/docker.sock stats --no-stream
--format '{{.CPUPerc}} {{.MemUsage}} {{.PIDs}}' "$ROS_ID" "$STAGING_ID"` during
the trial; report actual budgets/measurements, not CPU/PID caps as RAM enforcement.

**Checkpoint 3: separately authorize the one Backend E2E WAIT. MAC**:

```bash
"$MOCK_VENV/bin/python" -B scripts/mock-robot-backend --run --config "$PRIVATE_MOCK_CONFIG" \
  > "$NEW_STDOUT_EVIDENCE" 2> "$NEW_STDERR_EVIDENCE"
mock_exit=$?
```

Do not put this behind set -e without capturing exit 2. Review private templates,
new evidence filename/0700 directory, TLS trust and reachability before starting.
No credentials on argv. Mac ordinary Python needs only websockets/jsonschema;
filesystem fsync support and actual dependency/platform execution remain unverified.
Review HOST `ip route get "$APPROVED_MAC_IP"` and MAC
`route -n get "$APPROVED_PI_IP"` plus certificate SAN/CA before the window;
routes alone do not prove port/TLS reachability. Actual authenticated WSS
reachability is observed only during this separately authorized trial. Do not
change firewall/routing or introduce an unauthenticated command path to fix it.
The 45 s template bounds connection through final drain; expected ONLINE/resume,
one durable dispatch receipt, one real one-second Agent result, ACK and later
empty-outbox heartbeat. Missing ready peer, stale/expired request, error or timeout
is FAIL, not grounds for retry or direct ROS injection.

**Stop/rollback, creator-owned only:** mock closes admission on PASS/FAIL/interrupt.
After correlated terminal/idle evidence, interrupt the owned Agent timeout/process
group, allow 2 s for its bounded WAIT worker; keep Gateway available to drain pending
results. Then interrupt the owned Gateway group with <=5 s cleanup grace. The
reviewed GNU timeout hard deadline is the backstop (120+5 Agent, 100+5 Gateway);
it is not proof of successful cleanup. Early failure closes admission immediately;
if idle/ownership is unknown, use only reviewed owned-group escalation and mark
BLOCKED/DELIVERY_UNCERTAIN. Verify zero owned descendants and no restart; record
container/state after-evidence. Stop a newly created dedicated Gateway container
only by creator-enrolled exact ID if separately authorized. Do not stop the shared
ROS container/legacy or signal any discovered/external PID by inference. Preserve
all DB/WAL/journal/evidence; no deletion, migration rollback, autostart or retry.
Exact early-stop signals, **only after matching the creator's recorded container,
boot ID, PID/start ticks and ownership**, in the respective container contexts:
ROS CONTAINER `kill -s INT -- "$OWNED_AGENT_TIMEOUT_PID"`, then GATEWAY CONTAINER
`kill -s INT -- "$OWNED_GATEWAY_TIMEOUT_PID"`. These target the enrolled timeout
supervisors, which must be verified to forward signals; they are not scanned PID
matches. A lost/unverified owner record blocks these commands. Do not translate
container PIDs into HOST kill targets or infer permission from a visible process.

## Evidence required for a live E2E PASS

Matching final stdout JSON/exit0 and fsynced journal are **necessary, not sufficient**.
Attach reviewed commit/base/new-image/container/boot/process identities, install
and launch hashes, exact config SHA/approval record (no secrets), before/after
inventory, DDS peer/QoS proof, resource observations and owned-stop evidence.
Show one real WAIT handler completion in Agent evidence and the matching
workflow_id/step_id/command_id/session_id/stream_id/result message/seq across
Gateway and mock, persisted command ACK and event ACK followed by drained outbox.
No unexpected publisher/process, hardware access or movement may occur. A mock
PASS alone cannot attest DDS source authenticity or production Backend behavior.
Any missing gate yields UNVERIFIED/BLOCKED; retain negative evidence without
renaming it PASS. FULL motion, cancellation/connectivity safety and production
Backend E2E remain separate acceptance work.

## Offline validation

Existing 289 tests plus SB-02C protocol/adapter/staging tests use fake peers,
in-memory journal collaborators and bounded temporary plain evidence files.
They exercise the actual JSON schema, pure Config validation, real Gateway
connected method with fake store/WebSocket, production runtime/storage helpers
through mocks, sealed-config FD semantics and production guard hash invariants.
They construct no ROS node, live server, SQLite store or hardware controller.
Target Mac WSS and installed Pi runtime are not exercised.

SB-02C verification: **323 unittest methods PASS (289 existing + 34 new),
0 failures/errors/skips**, on host Python3.13.5 with jsonschema4.19.2. The
unchanged target requirements pin jsonschema4.25.1/websockets16.1.1; that target
dependency/runtime combination was not installed or executed. Four new Python
files pass Python3.10 grammar parsing; existing/new shell scripts pass bash -n;
JSON templates parse and whitespace checks pass. Schema logic is exercised with
the available host library, while pinned Mac/Pi compatibility remains a live
deployment gate. No Gateway/Agent process, real WebSocket peer or DB initializer
ran in these tests.

```bash
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=ops timeout 60s python3 -B -m unittest discover -s ops/tests -p 'test_*.py' -v
bash -n ops/container/gateway-staging-entrypoint.sh
git diff --check
```

NO_RUNTIME_ACTIVATION / NO_CONTAINER_MUTATION / NO_HARDWARE_ACTIVATION /
NO_BACKEND_E2E.
