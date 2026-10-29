# C8-PREP: real MQTT Gateway to isolated ROS WAIT Agent

2026-10-26: **owned observation/recovery implemented and tested offline** from
`d4bb6548e174a83a2790923e0ade2aa4ae7aa1c3` on `feat/mqtt-robot-integration`.
Backend `b129865312f81ea956ddf6667337058294fcac97` and its reported 80 Java +
42 Backend Python + 11 upstream Agent Python passes are coordinator-supplied
facts, not Robot-side verification. **C8-LIVE remains NO-GO; not executed.**
No runtime activation, sockets, Docker commands, SSH, private runtime journal or
credential reads, deployed configuration changes, or permission escalation were
used for this continuation. Tracked `enabled:false` and `expected_command_ids:null`
remain unchanged; the untracked `tructure"` remains untouched.

2026-10-25: offline implementation complete; **C8-LIVE NO-GO**. No runtime,
container, MQTT connection or hardware was started. Live approval is separate.
The Backend coordinator's C7-LIVE-02 exit 0 is a supplied fact; its retained
evidence and state were not opened. FULL/navigation/camera/motor/AI remain disabled.

## Source assessment and minimum changes

Baseline: branch `feat/mqtt-robot-integration`, `4caef9c`. The tracked worktree
was clean; the pre-existing untracked `tructure"` was left untouched and unstaged.

| Existing source | Reused behavior / remaining gap addressed |
| --- | --- |
| `ros2_ws/src/robot_mqtt_gateway` (C5) | Actual MQTT implementation: unchanged canonical schema/serialization, strict validation, MQTT 5 verified TLS, QoS 1, manual inbound PUBACK, bounded reconnect/queues, durable SQLite journal, fingerprint conflicts, immutable outbox/replay, application ACKs and tombstones. Extended this package; no replacement Gateway. |
| `ros2_ws/src/robot_gateway` | Historical HTTPS/WSS/G4 implementation, not the MQTT Gateway. Preserved; never imported by C8. |
| `robot_mqtt_gateway/ros_bridge.py` | Existing String publisher `/robot_agent/step_request`, result subscription `/robot_agent/step_result`, exact two-node graph check and absence of `/cmd_vel` endpoints. Reused unchanged. |
| `robot_agent/wait_only_test_node.py`, `isolated_wait.py`, `request_pipeline.py`, `steps/condition.py` | Actual hardware-isolated Agent pipeline/dispatcher/one-second WAIT handler. No normal Agent, RRC, Nav2, TF, camera or AI adapters constructed. Added exclusive startup lock and graceful SIGTERM only to isolated entrypoint. |
| `docker/robot-mqtt-gateway.Dockerfile` | Existing independent ARM64 Gateway image, nonroot/read-only/no devices, no Agent/hardware packages; reused unchanged. Build not executed. |
| `docker/Dockerfile`, existing ROS container | Full ROS/hardware-capable image exists, but C8 selects only the isolated source entrypoint inside the retained container. Actual PID1, installed dependencies and mounts remain UNVERIFIED. |
| `ops/mqtt/compose.staging.yaml`, `cyclonedds.xml.example` | Historical C5 bridge topology assumes `.2/.3` on a nonexistent external network; incompatible with reported host-network ROS. Preserved. Separate C8 profile uses host networking with loopback-only DDS; actual DDS compatibility/containment remains UNVERIFIED. |
| `ops/robot_ops/stationary_runtime.py`, Simple Bringup planners | Stationary startup also starts sensors/camera/AI, so must not be used for C8. FULL/MINIMAL planners and `robot-up/status/down` behavior unchanged. C8 adds only explicit staging/status/stop commands below. |

C8 reuses the full C5 execution pipeline already present. New local
`expected_command_ids` binds admission to one actual Backend command/run/step tuple;
`--run-c8-wait-only` requires it. This is local staging configuration, **not a wire
field or protocol**. It prevents unexpired queued C7/other commands from executing
against a fresh C8 journal. Configure only newly committed Backend IDs, never
synthetic IDs or a previously executed C7 tuple. Existing C5 staging CLI remains.

Connection epoch changes, observed MQTT disconnect, in-flight DDS graph loss,
authority loss or clock drift now commit FAILED before expiry (otherwise REVIEW),
never revive or republish a request. Final publication and result commit are
serialized against MQTT callbacks. Failed COMMAND_ACK queuing also prevents
dispatch. A ROS timeout uses the existing command deadline minus the configured
one-second transit margin; no separate execution timing protocol was added.

SUCCEEDED requires the actual correlated ROS StepResult, the exact WAIT output,
and at least one monotonic second since dispatch. Agent FAILED preserves its
error text, trimmed/bounded to the contract limit of 256 Unicode code points; MQTT
failure output is null. Arbitrary errors are not printed in Gateway diagnostics.
Gateway-generated uncertainty/timeout errors are explicit failures, never claims
that the Agent completed. Late/duplicate results cannot replace a cached outcome.

## Exact contracts and ownership

Canonical sources: [MQTT v2 contract](../../docs/contracts/mqtt-v2/robot-gateway-mqtt-v2.md)
and [schema](../../docs/contracts/mqtt-v2/mqtt-v2.schema.json), unchanged byte-for-byte.

| Topic under `hsmibot/v2/robots/hsmibot/` | Gateway operation |
| --- | --- |
| `commands` | Subscribe COMMAND, only CONDITION/WAIT, `input:{"duration_seconds":1}` |
| `command-acks` | Publish COMMAND_ACK, `status:"RECEIVED"` after durable receipt |
| `step-results` | Publish actual mapped STEP_RESULT, SUCCEEDED or FAILED, durable before publication |
| `result-acks` | Subscribe RESULT_ACK, `status:"ACCEPTED"`; commit before inbound PUBACK |

Every message preserves integer `commandId`, `missionId`, `missionStepId`, plus
schemaVersion 1 and robotId `hsmibot`. ROS uses the existing five-field request
`workflow_id,step_id,type,action,params`; private ROS string IDs are stored in the
journal, including a random step suffix. Actual Agent result fields are
`workflow_id,step_id,status,output,error`. No new ROS message type is introduced.

Duplicates re-ACK and replay the identical cached result as specified by the contract;
they never execute again. Expired new, malformed, unsupported, wrong-scope or
unauthorized commands receive no application ACK/result. Conflicting reuse is
rejected. ACKED tombstones survive forever. Lost RESULT_ACK retries keep identical
payloads through reconnect/restart; ambiguous restart intent is never rerun.

Use the existing robot principal `hsmibot-robot`, TLS hostname
`hsmibot.tailefcec3.ts.net:8883`, prefix `hsmibot/v2`, and the same canonical Backend
database. Broker ACL/exclusive credential custody remain external authority:
MQTT does not disclose publishing username in COMMAND. Do not run the C7 Mock,
historical Gateway, another Agent or another MQTT consumer using that identity.

C8 Gateway uses its own **persistent** journal directory, never C7 mock state or
evidence. Keep it for all later retries/restarts; changing the expected tuple does
not authorize deleting its tombstones. Same-directory Gateway locking, one fixed
Compose container name, Agent locking before ROS init, and exact graph checks
detect competing ownership. Host/other-container process inspection and exclusive
credential custody are still necessary; these locks are not distributed leases.

## Verified observation interfaces and limits (2026-10-26)

Source inspected: this runbook, `c8_agent_owner.py`, `c8_preflight.py`,
`c8-agent.sh`, `compose.c8.yaml`, Gateway `__main__.py`, `journal.py`, `engine.py`,
and the isolated Agent lock/entrypoint. MQTT, Engine, journal writer, Agent
execution and WAIT-only admission contracts required no changes.

| Claim | Existing interface and minimum missing support |
| --- | --- |
| Gateway ready and owned | `Journal` holds an exclusive same-directory flock; `__main__.py` samples transport SUBACK readiness and `RosBridge.ready()` on its existing node. Stdout alone lacked freshness and process identity. C8 now opts into `--observation-dir /tmp/c8-observation`, with exclusive 0700 directory creation and atomic 0600 `status.json` replacement. No new DDS participant. |
| Agent actually started | `wait_only_test_node.instance_lock()` writes PID + `/proc` start tick before ROS init. `c8_agent_owner.py observe` now requires the lock to be held, matching PID/start/entrypoint and a stable pidfd. This proves process observation, not ROS readiness; the exact Gateway graph is the readiness gate. |
| Agent actually terminated | Old `down` only requested SIGTERM, and status exit 2 conflated missing/stale/error states. New `observe` retains its pidfd through natural exit; `down --pid PID --start START` sends SIGTERM to that retained, revalidated identity and polls to a finite deadline. Only `OWNED_WAIT_AGENT_EXIT_CONFIRMED` and successful observer completion prove exit. It cannot obtain another parent's exit code. |
| RESULT_ACK received and committed | `Engine.receive` validates the exact v2 RESULT_ACK, then `Journal.acknowledge` checks all three IDs and existing result and commits `ACKED` before inbound PUBACK. New `c8_observe.py acked` inspects this state after stop without constructing a writer or recovery Engine. The schema does not retain the original ACK envelope, timestamp or MQTT principal. Backend outbound ACK evidence must be matched live. |
| Gateway stopped | Existing SIGTERM finally block closes Engine, transport, node, ROS and journal. A successful Compose stop request alone does not prove this. Capture exact container ID + start time, bounded `docker wait`, then validate allowlisted terminal metadata with `c8_observe.py gateway-exited`; require exited/PID 0/exit 0/no OOM/no restart/no engine error. This metadata must be captured live. |
| Failure/uncertainty | Existing FAILED result, REVIEW, UNCONFIRMED, diagnostics and fixed runtime exit codes remain. New observation failures return 2, never an execution/exit claim. Cleanup attempts every owned close and preserves an earlier execution exception; cleanup failure during a normal stop makes the stop unsuccessful. No process restart or command retry is introduced. |

`c8_preflight.py --status` remains metadata-only, exit 2 and `live_ready:false`;
it grants neither readiness nor cleanup evidence. MQTT connectivity/PUBACK,
stdout, a missing owner, and a successful stop request are each insufficient.

The test-only `ops/mqtt/c8_observe.py` imports the Gateway's pure observation and
protocol modules. It never imports ROS/Paho, starts a process, connects to Docker,
or reads credentials. Use Python 3.10+ with the existing jsonschema dependency,
inside the observed process's PID/filesystem namespace for `ready`, and as the
journal owner for `acked`. Host use needs `PYTHONPATH=ros2_ws/src/robot_mqtt_gateway`.

| Interface | Evidence and successful exit condition |
| --- | --- |
| `c8_agent_owner.py status` | Legacy process check only; no readiness or exit attestation. |
| `c8_agent_owner.py observe --timeout 95` | Immediately emits `OWNED_WAIT_AGENT_OBSERVED` with `pid,start,readiness_verified:false`, then retains pidfd. Within the bound emits `OWNED_WAIT_AGENT_EXIT_CONFIRMED` with the same identity and `exit_code:null`; exit 0. Missing owner/unsupported pidfd/owner change/poll error/timeout: exit 2, no confirmed-exit event. |
| `c8_agent_owner.py down --pid PID --start START --timeout 10` | Requires identity captured during this launch; revalidates it after opening pidfd, sends only SIGTERM, waits for exit. Same event fields as `observe`. No SIGKILL or broad kill fallback in this helper. |
| `c8_observe.py ready --directory /tmp/c8-observation --ids C W S [--instance INSTANCE]` | Requires same-uid private paths, age 0..7 monotonic seconds, live matching PID/start and `-m robot_mqtt_gateway` command line, unsignaled pidfd, exact integer IDs and optional pinned instance. Requires lifecycle `running`, MQTT + exact ROS graph + authority + clock booleans all true. Returns snapshot/exit 0; otherwise exit 2. |
| `c8_observe.py acked --directory STATE --namespace NAMESPACE --ids C W S` | Acquires an existing lock read-only/exclusively without waiting; refuses an active writer, unsafe/missing files, namespace/ID/fingerprint/result conflicts or nonempty WAL. Opens SQLite `mode=ro&immutable=1` only after those gates. Returns `C8_JOURNAL_INSPECTED`, IDs, namespace, state, `acked`, result status/SHA256, command fingerprint and private ROS IDs. Exit 0 only for ACKED + SUCCEEDED; `live_execution_verified:false` always. Other states are inspectable but return 2. No file creation, checkpoint, schema setup, dispatch or retry. |
| `c8_observe.py gateway-exited --metadata-file FILE --container-id ID --started-at START` | Validates operator-captured metadata for that exact launch. Returns `OWNED_GATEWAY_EXIT_CONFIRMED`, container ID/start/finish, exit code 0, restart count 0, PID 0. Bad/missing/conflicting metadata: exit 2. Offline fixture metadata proves only the validator. |

Snapshot fields are `instance` (random per launch), `pid`, `start` (Linux start
tick), `observed_monotonic`, `lifecycle`, `expected_command_ids` plus, while running,
`mqtt_connected`, `ros_wait_graph_ready`, `mqtt_epoch`, `authority_valid`,
`clock_consistent`, `diagnostics`, `full_ready:false`, `minimal_ready:false`.
The existing five-second report timer writes the snapshot. Startup can have no
snapshot or `starting`; teardown writes `stopping`. A conflicting observation
directory fails startup; do not delete it to bypass an ownership question. The
snapshot is transient, not a durable result or authorization. Pin its instance
after first verification and retain the exact Docker container identity too.

Journal inspection deliberately occurs **after verified Gateway stop**. Normal
last-connection SQLite close checkpoints/removes its WAL. A nonempty WAL after a
crash is NO-GO for this tool: `immutable=1` would ignore pending transactions, and
plain `mode=ro` may create/write shared-memory sidecars. Preserve DB/WAL/SHM; a
separately authorized owner must inspect a consistent complete copy including WAL
with SQLite-aware recovery, without launching Gateway/Agent or redispatching.
Do not delete sidecars, force a checkpoint on the original, infer ACKED from the
main DB, or restart a runtime merely to inspect it. Even clean ACKED does not
independently prove Backend database success, broker identity, physical safety,
or the raw Agent result; those require the correlated controlled live evidence.

## Offline verification performed (original baseline)

Tests use real SQLite/schema, injected clocks, fake ROS/transport, and actual
isolated Agent source/dispatcher. No live sockets, ROS context or hardware is used.
The import guard rejects RRC, GPIO/I2C/serial, Nav2, camera, TF and AI imports.
Startup tests also forbid socket creation, child processes and device opens and
verify no initial publications, timers or motor-zero commands.

```sh
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=/tmp/c8-python:ros2_ws/src/robot_mqtt_gateway python3 -B -m unittest discover -s ros2_ws/src/robot_mqtt_gateway/test
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=ops python3 -B -m unittest discover -s ops/tests
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=ros2_ws/src/robot_agent python3 -B -m unittest discover -s ros2_ws/src/robot_agent/test -p test_isolated_wait_agent.py
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=/tmp/c8-python:ros2_ws/src/robot_mqtt_gateway python3 -B -m unittest discover -s ops/mqtt/tests
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=/tmp/c8-python:ros2_ws/src/robot_mqtt_gateway python3 -B -m unittest discover -s ops/mqtt/broker/tests
```

Results: **100 Gateway (17 focused C8), 195 operations, 14 isolated Agent,
35 C7 Mock, 27 broker = 371 passed**, zero failures/skips. Host jsonschema 4.19.2
and PyYAML 6.0.2 match the pins. Paho 2.1.0 was downloaded only to `/tmp/c8-python`
for mocked tests; no production package or credential was changed. Broader
pytest/rclpy-dependent historical suites were not run (not installed); historical
code is unchanged. Shell, JSON/YAML/XML parsing, Python 3.10 syntax, disabled
configuration checks, contract hashes and Git whitespace checks also passed.
Compose `config --quiet` was rendered with nonsecret fixture paths only, without
contacting the Docker daemon. No staging mounts or production files were opened.

## Staging and preflight commands — prepared, NOT executed

Run from `/home/hsmibot/GFA26SE22-HSMIBot` in a Docker-authorized operator shell
**only after separate approval for live staging**. Do not dump Docker Config.Env,
read credentials, copy a password/key, or open C7 state/evidence. The following
read-only metadata commands may be used before startup:

```sh
python3 -B ops/mqtt/c8_preflight.py --status
docker ps -a --format '{{.Names}} {{.State}} {{.Networks}}'
docker inspect gfa26se22-hsmibot-ros --format 'status={{.State.Status}} network={{.HostConfig.NetworkMode}} entrypoint={{json .Config.Entrypoint}} cmd={{json .Config.Cmd}} tty={{.Config.Tty}} stdin={{.Config.OpenStdin}} mounts={{range .Mounts}}{{.Source}}:{{.Destination}} {{end}}'
docker inspect hsmibot-c6-broker-broker-1 --format 'status={{.State.Status}} health={{if .State.Health}}{{.State.Health.Status}}{{else}}none{{end}}'
pgrep -af 'mock_robot.py|robot_mqtt_gateway|robot_agent|ros2 launch|start_hsmibot'
timedatectl show -p NTPSynchronized
```

`c8_preflight` is deliberately metadata-only and always returns 2/live_ready=false;
it lists missing/unhealthy Broker, incompatible ROS network and conflicting
container owners. It does not certify host process ownership, credentials or DDS.
`pgrep` matches must be reviewed (including its own shell); inspect `docker top`
for any running robot container. Never blindly kill a matching process.

**Stop here** unless the Broker owner separately restores/verifies C6 health and
TLS/ACL and confirms sole Backend/robot credential custody. No broker restart,
recreate, settings change or troubleshooting mutation is authorized by C8-PREP.
Current supplied state is Broker Exited(255), ROS Exited(137). This session could
not refresh Docker metadata: socket access denied; `sudo -n` requires a password.

Before `docker start`, inspect the retained ROS container's PID1/entrypoint and
confirm it is a benign idle shell, stays running, and starts no hardware/services.
Image Dockerfile alone does not prove the deployed entrypoint. If this cannot be
confirmed, **NO-GO**: do not replace/recreate the container or start it speculatively.
Verify ROS Humble, Python 3.10, rclpy/std_msgs, CycloneDDS and local XML support with
the runtime owner before execution. No workspace rebuild is required by this source
entrypoint. If a dependency is missing, stop for a separately reviewed change.

Use these nonsecret external paths and set the guarded variables to existing
operator-provisioned paths/digest and actual committed Backend IDs. Their exact
values are prerequisites, not values inferred from C7 evidence:

```sh
export HSMIBOT_C8_STATE_DIR=/var/lib/hsmibot-c8/journal
export HSMIBOT_C8_CONFIG_FILE=/etc/hsmibot-c8/gateway.json
export HSMIBOT_C8_AUTHORITY_FILE=/etc/hsmibot-c8/authority-review.json
export HSMIBOT_C8_DDS_FILE="$PWD/ops/mqtt/cyclonedds.c8.xml"
: "${HSMIBOT_C8_CA_FILE:?absolute existing operator-provisioned public CA path}"
: "${HSMIBOT_C8_PASSWORD_FILE:?absolute existing robot client password-file path}"
: "${HSMIBOT_ROS_BASE_IMAGE:?approved immutable ARM64 ROS image digest}"
: "${C8_COMMAND_ID:?actual newly committed Backend commandId}"
: "${C8_MISSION_ID:?actual Backend missionId}"
: "${C8_MISSION_STEP_ID:?actual Backend missionStepId}"
export HSMIBOT_C8_CA_FILE HSMIBOT_C8_PASSWORD_FILE HSMIBOT_ROS_BASE_IMAGE
export C8_COMMAND_ID C8_MISSION_ID C8_MISSION_STEP_ID
```

Operator provisions the C8 state directory 0700 owned by 10001:10001, nonsecret
config 0644, and review/password regular files 0600 readable by uid 10001. If the existing
robot client password file is not compatible, owner must provision the existing
principal for this runtime separately; do not read/copy credentials as a workaround.
Do not point C8 at the broker's hashed password database. Journal storage must
support fsync/flock/WAL; no tmpfs. Initial state must be dedicated to C8; subsequent
staging must retain the original C8 journal. Do not alter ownership of C7 artifacts.

For **first C8 staging only**, these commands create only fresh nonsecret C8
configuration and an empty dedicated journal directory. Refuse existing paths;
on subsequent sessions preserve/reuse them instead of repeating initialization:

```sh
(
set -eu
sudo test ! -e "$HSMIBOT_C8_CONFIG_FILE"
sudo test ! -e "$HSMIBOT_C8_AUTHORITY_FILE"
sudo test ! -e "$HSMIBOT_C8_STATE_DIR"
sudo install -d -m 0755 /etc/hsmibot-c8 /var/lib/hsmibot-c8
sudo install -d -m 0700 -o 10001 -g 10001 "$HSMIBOT_C8_STATE_DIR"
export C8_CONFIG_DRAFT="$(mktemp /tmp/hsmibot-c8-config.XXXXXX)"
python3 -B - <<'PY'
import json, os
from pathlib import Path
config = json.loads(Path('ops/mqtt/gateway.c8.json.example').read_text())
config['expected_command_ids'] = [int(os.environ[key]) for key in
    ('C8_COMMAND_ID', 'C8_MISSION_ID', 'C8_MISSION_STEP_ID')]
Path(os.environ['C8_CONFIG_DRAFT']).write_text(json.dumps(config, indent=2) + '\n')
PY
sudo install -m 0644 -o 10001 -g 10001 "$C8_CONFIG_DRAFT" "$HSMIBOT_C8_CONFIG_FILE"
sudo install -m 0600 -o 10001 -g 10001 ops/mqtt/authority-review.json.example "$HSMIBOT_C8_AUTHORITY_FILE"
sudoedit "$HSMIBOT_C8_AUTHORITY_FILE"
sudoedit "$HSMIBOT_C8_CONFIG_FILE"
)
```

The draft stays disabled until the operator edits it after verification. No
credential is generated, read or copied by these commands.

Prepare external config from `gateway.c8.json.example`, explicitly set
`expected_command_ids:[commandId,missionId,missionStepId]` as JSON integers, and only
after all gates set `enabled:true`. Use `authority-review.json.example` for the
existing exact review shape, real broker host and validity <=24 hours; each boolean
must be independently verified before setting true. No blanket auto-attestation.
TLS hostname/SAN/chain and DNS from both Gateway and Backend, synchronized clocks,
canonical DB, and DDS containment must be verified by their owners. Loopback XML
does not authenticate other local processes: enforce controlled local participant
ownership or reviewed DDS security. Do not allow stationary/domain-78 processes.

```sh
PYTHONPATH=ros2_ws/src/robot_mqtt_gateway python3 -B -m robot_mqtt_gateway --config "$HSMIBOT_C8_CONFIG_FILE" --check-config
docker compose -p hsmibot-c8 -f ops/mqtt/compose.c8.yaml --profile c8-wait config --quiet
docker compose -p hsmibot-c8 -f ops/mqtt/compose.c8.yaml --profile c8-wait build robot-mqtt-gateway
```

The C8 profile creates only the independent Gateway: host network, uid 10001,
read-only root, no devices/capabilities/Docker socket, one persistent state bind,
restart disabled. It neither attaches/recreates ROS nor changes Broker networking.
DDS is unicast on loopback with domain 78/CycloneDDS in both processes. MQTT goes
through the existing tailnet TLS listener, with normal certificate hostname checks.
Actual image build/ARM64 dependencies, DNS, DDS interface selection and host
containment remain UNVERIFIED. Do not fall back to LAN DDS or insecure TLS.

## One controlled C8-LIVE exchange — separate approval required

The existing CLI primitives validate observations and exits, but did not own the
Agent launch, enforce the overall observation deadline, retain child completion,
or assemble correlated evidence. `c8_run.py` supplies only that orchestration.
It never publishes MQTT, invokes a Backend API, enables config, installs anything,
or starts/stops the ROS container or Broker. Engine, Agent execution, Compose,
`c8-agent.sh` and the wire contracts are unchanged.

**Before launch:** independently satisfy the staging/authority gates above, have
separate live authorization, a new committed Backend-owned tuple, and coordinated
unexpired delivery **after** readiness. The owner must restore the retained ROS
container to its verified benign idle running state and stage the pure WAIT
source below. Reserve its exact container ID and a reviewed stopped Compose
Gateway exclusively for this run; no other session may start/adopt them. Source
image, mounts, PID1, TLS/DDS/principals and clock checks remain owner gates. No
post-run ACKED, result, exit record or Backend terminal GET is required to grant
permission for this single test; those are its acceptance criteria.

All commands below are future live commands; none was executed offline. Retain
the exact existing ROS container. Stage only the tracked import closure, never
normal Agent/hardware packages or an installed workspace overlay:

```sh
C8_SOURCE_STAGE=$(mktemp -d /tmp/hsmibot-c8-source.XXXXXX)
git archive --format=tar HEAD:ros2_ws/src/robot_agent robot_agent/__init__.py robot_agent/models.py robot_agent/registry.py robot_agent/dispatcher.py robot_agent/request_pipeline.py robot_agent/isolated_wait.py robot_agent/wait_only_test_node.py robot_agent/steps/__init__.py robot_agent/steps/base.py robot_agent/steps/condition.py | tar -x -C "$C8_SOURCE_STAGE"
chmod -R a+rX "$C8_SOURCE_STAGE"
C8_ROS_CONTAINER_ID=$(docker inspect --format '{{.Id}}' gfa26se22-hsmibot-ros)
docker cp "$C8_SOURCE_STAGE/." "$C8_ROS_CONTAINER_ID:/tmp/hsmibot-c8-agent-source"
docker cp ops/mqtt/c8-agent.sh "$C8_ROS_CONTAINER_ID:/tmp/hsmibot-c8-agent.sh"
docker cp ops/mqtt/c8_agent_owner.py "$C8_ROS_CONTAINER_ID:/tmp/hsmibot-c8-agent-owner.py"
docker cp ops/mqtt/cyclonedds.c8.xml "$C8_ROS_CONTAINER_ID:/tmp/hsmibot-c8-cyclonedds.xml"
docker compose -p hsmibot-c8 -f ops/mqtt/compose.c8.yaml --profile c8-wait create --no-recreate --no-build --pull never robot-mqtt-gateway
C8_GATEWAY_CONTAINER_ID=$(docker inspect --format '{{.Id}}' hsmibot-c8-mqtt-gateway)
```

Do not overwrite active source or create/rebuild/pull an image as a fallback.
`C8_EVIDENCE_DIR` must name a **nonexistent absolute directory**, under an approved
operator-owned evidence parent, outside C7 and the journal. The launcher creates
it 0700 and refuses reuse. Its host-side Python needs the existing Gateway package
on PYTHONPATH and jsonschema; it does not need ROS or Paho. Invoke once in the
foreground from the repo; do not repeat the command after failure:

```sh
: "${C8_EVIDENCE_DIR:?fresh nonexistent absolute evidence directory}"
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=ros2_ws/src/robot_mqtt_gateway python3 -B ops/mqtt/c8_run.py run --live-approved --ros-container "$C8_ROS_CONTAINER_ID" --gateway-container "$C8_GATEWAY_CONTAINER_ID" --ids "$C8_COMMAND_ID" "$C8_MISSION_ID" "$C8_MISSION_STEP_ID" --evidence-dir "$C8_EVIDENCE_DIR"
```

The launcher owns one local flock, verifies exact full container IDs, requires the
Gateway stopped/restart-disabled with no restarts, then launches exactly one
container-side `c8_agent_owner.py launch`. This starts the existing `c8-agent.sh`
as a direct child, emits `OWNED_WAIT_AGENT_LAUNCHED` with PID/start, waits at most
90 seconds, sends TERM then waits five seconds, then KILL with a two-second exit
confirmation bound if needed. It reports `OWNED_WAIT_AGENT_REAPED`, actual child
exit code and `bounded_out`; timeout always fails. PID/start alone is not Agent
startup proof: the launcher also verifies that exact child against the held Agent
lock and starts the retained-pidfd observer with those IDs. No other owner can be
substituted. Read-only startup observations have a ten-second window; the child
launch and Gateway start are never retried.

The launcher starts only the reserved Gateway ID, records its start time, copies
`c8_observe.py` into tmpfs, and waits at most ten seconds for the existing owned
snapshot validation. `C8_OWNED_READY` + private `ready.json` means the owner can
coordinate the **sole Backend dispatch**. This is local readiness, not permission
or result evidence. It repeatedly samples `ready --instance` and Agent/observer
liveness; any lost observation fails closed. The **60-second observation deadline
includes startup**, leaving time for cleanup before the Agent's independent
bound. It never dispatches, retries, restarts, or waits indefinitely for Backend.

After the Backend supplies its real exchange and terminal GET, request shutdown
from the same operator account in another shell. This marker is only a stop
request and conveys no success assertion:

```sh
printf 'STOP\n' > "$C8_EVIDENCE_DIR/request-stop"
```

Deadline expiry, SIGINT/SIGTERM, malformed evidence or any failure also enters
cleanup. The launcher stops/waits for the recorded Gateway first, verifies its
exact start/terminal metadata, then calls `down` for only the recorded Agent
PID/start if the retained ROS container has not restarted. It waits for both
local clients, requires observer exit confirmation and supervisor reap evidence
at collection, and retains Gateway logs since that exact startup. Every Docker
call/client wait has a finite bound (1–20 seconds); cleanup attempts all owners
and records failures separately from `primary_failure`. A stuck local Docker
client is terminated/reaped without claiming that the remote Agent exited.

A clean launcher exit means **owned lifecycle collection completed**, not E2E
success. `run.json` always has `execution_success_verified:false`. Preserve
`before.json`, `agent-owner.json`, `owners.json`, `ready.json`, `run.json`,
`agent-launch.log`, `agent-observer.log`, `gateway.log`, `gateway-exit.json` and
all failure artifacts. `agent-owner.json`/`owners.json` are written as soon as
identities are known so interrupted runs can be reconciled. If the host/exec
session is killed unexpectedly, do not assume remote exit or timer behavior:
verify retained identities live. SIGKILL, host loss, Docker permission loss or an
unresponsive daemon cannot be turned into a guaranteed shutdown by this tool.
Missing evidence is an uncertain outcome, never a successful test.

**After shutdown:** the authorized journal owner runs the existing read-only
inspector, preserving its exit status and exporting its JSON for the collector.
This requires host-side uid 10001/source/dependency access already arranged by
the owner; no automatic escalation, chmod/chown, runtime restart or journal copy
is performed by the launcher. Preserve DB/WAL/SHM and refuse pending WAL as above:

```sh
PYTHONPATH=ros2_ws/src/robot_mqtt_gateway python3 -B ops/mqtt/c8_observe.py acked --directory "$HSMIBOT_C8_STATE_DIR" --namespace 'hsmibot.tailefcec3.ts.net:8883/hsmibot/v2' --ids "$C8_COMMAND_ID" "$C8_MISSION_ID" "$C8_MISSION_STEP_ID"
```

The coordinator supplies three separate private 0600 files containing its actual
canonical COMMAND, received STEP_RESULT, and sent RESULT_ACK frames for this run.
These are exported observations, never synthetic fixtures or terminal-published
MQTT messages. The inspector JSON must likewise come from the successful actual
read-only inspection. Use absolute paths; do not put credentials into evidence.
The collecting operator needs authorized read access, without changing journal
permissions. Run this **read-only, offline-capable** collector after those files
exist; missing files do not block launch, but they do block acceptance:

```sh
PYTHONPATH=ros2_ws/src/robot_mqtt_gateway python3 -B ops/mqtt/c8_run.py collect --evidence-dir "$C8_EVIDENCE_DIR" --backend-command "$C8_BACKEND_COMMAND_FILE" --backend-result "$C8_BACKEND_RESULT_FILE" --backend-ack "$C8_BACKEND_ACK_FILE" --journal-inspection "$C8_JOURNAL_INSPECTION_FILE"
```

Collector exit 0 requires: clean recorded run, matching Backend integer tuple and
schemas, exact command fingerprint and result SHA256 in ACKED inspection with the
approved namespace, exactly one accepted actual ROS WAIT result matching private
ROS IDs/output, matching observed/confirmed Agent PID/start plus direct-child
exit 0 without timeout, and clean exact-launch Gateway terminal metadata. Failed,
missing, stale-scope, duplicate or conflicting evidence returns 2. Logs alone,
a stop request, MQTT connection/PUBACK, status exit 2, or successful Docker-client
exit cannot pass it. It outputs `C8_ROBOT_EVIDENCE_CORRELATED`,
`robot_evidence_complete:true`, `backend_database_success_verified:false`,
`c8_live_go:false`; it does not independently authenticate exported files or
verify Backend database state. The coordinator must separately retain/review the
canonical StepRun/TaskRun/WorkflowRun terminal GET and actual principal custody.

## Owned rollback — future live commands only

For normal stop use `request-stop`; for failure let the foreground launcher's
finally block finish. Keep its first failure and every cleanup failure. Never
rerun to manufacture a passing record. If interrupted before completion, review
`agent-owner.json`/`owners.json` and metadata; only a still-reserved matching
Gateway start and unchanged ROS container identity authorize these actions:

```sh
timeout --signal=TERM --kill-after=2s 20s docker stop -t 15 "$C8_GATEWAY_CONTAINER_ID"
timeout --signal=TERM --kill-after=2s 5s docker wait "$C8_GATEWAY_CONTAINER_ID"
timeout --signal=TERM --kill-after=2s 8s docker exec -u ubuntu "$C8_ROS_CONTAINER_ID" python3 -B /tmp/hsmibot-c8-agent-owner.py down --pid "$C8_AGENT_PID" --start "$C8_AGENT_START" --timeout 5
timeout --signal=TERM --kill-after=2s 5s docker inspect --format '{"id":{{json .Id}},"name":{{json .Name}},"started_at":{{json .State.StartedAt}},"finished_at":{{json .State.FinishedAt}},"status":{{json .State.Status}},"running":{{json .State.Running}},"pid":{{json .State.Pid}},"exit_code":{{json .State.ExitCode}},"oom_killed":{{json .State.OOMKilled}},"error":{{json .State.Error}},"restart_count":{{json .RestartCount}}}' "$C8_GATEWAY_CONTAINER_ID" > "$C8_EVIDENCE_DIR/gateway-exit-recovery.json"
PYTHONPATH=ros2_ws/src/robot_mqtt_gateway python3 -B ops/mqtt/c8_observe.py gateway-exited --metadata-file "$C8_EVIDENCE_DIR/gateway-exit-recovery.json" --container-id "$C8_GATEWAY_CONTAINER_ID" --started-at "$C8_GATEWAY_STARTED_AT"
```

Use the existing `gateway-exited` validator on allowlisted post-wait metadata and
require retained pidfd/child-reap proof; successful requests or missing owners do
not prove exit. Set PID/start variables from the reviewed owner records, including
`C8_GATEWAY_STARTED_AT`; never from a replacement runtime. Do not signal a changed
owner. The launcher never starts/stops the
ROS container, so its owner alone restores that container if prior staging
started it. Leave Gateway stopped/restart-disabled, have the staging owner return
external `enabled` to false, and preserve containers/images, C8 journal/WAL/
tombstones and evidence. No Compose down, deletion, broker mutation, C7 restart,
state reset, broad kill or command retry is rollback.

## GO / NO-GO and remaining blockers

**GO: C8-PREP source implementation and offline verification. NO-GO: C8-LIVE.**
Pre-run prerequisites remain **UNVERIFIED**, not READY. Post-run result/ACK/exit
evidence is an acceptance condition, not a prerequisite for starting the approved test:

- Before launch, arrange authorized uid 10001 read-only inspection/export access,
  coordinator frame export and terminal GET review, and exclusive reserved
  container ownership. Do not require ACKED/result/exit files before launch.
  Afterward, real correlated ROS/Backend/ACKED/exit evidence is mandatory for
  acceptance; nonempty WAL or unavailable evidence means NO-GO acceptance.
- Complete pinned-dependency offline regression: this continuation's host lacks
  `paho-mqtt==2.1.0`. Re-run the 13 transport and 5 C7 readiness tests in the
  existing pinned offline environment before live GO; do not substitute API stubs
  or a network download under this offline-only authorization.
- Broker currently reported Exited(255); restoration/health/TLS/ACL belongs to its
  owner under separate approval. Previous C6 health/C7 success is not current health.
- Docker access, existing ROS Exited(137) cause, benign PID1, runtime dependencies,
  source staging access and ability to retain the exact existing container.
- ARM64 Gateway image build, matching Humble/CycloneDDS, loopback XML/traffic,
  exact two-node graph and controlled local participant access.
- Existing client credential mount ownership without copying secrets, current DNS/
  certificate checks, exclusive principals/canonical DB, synchronized clocks and
  truthful expiring authority review.
- New Backend-owned tuple/expiry/dispatch coordination, dedicated persistent C8
  journal and transition away from the C7 Mock; separate explicit live approval.

These are live gates; none was bypassed to claim offline completion. No hardware
adapter or motor-zero call lies in the reviewed WAIT-only import/startup closure.

## Bounded launcher verification (2026-10-26)

Baseline `3785029b1d63d8b1bbbddebf7e98803b89bdae22`; **381 tests passed**:
115 Gateway (including 14 new launcher/collector tests), 195 operations, 14 isolated
Agent, 30 C7 and 27 Broker. The same 13 Paho transport + 5 C7 readiness tests remain
dependency-blocked: no Paho install/download/stub or runtime was used. Python 3.10
AST compatibility, shell syntax, disabled example configuration, protected source
identity and whitespace checks also passed.

The new tests simulate direct-child timeout/reap/KILL fallback, approval guard,
single startup, incomplete live events, missing ownership, absolute deadlines,
ambiguous start, conflicting evidence directories, changed Gateway/ROS ownership,
interruptions with cleanup failures, and full correlation against actual temporary
SQLite ACKED state. Missing/conflicting frames, result hashes, ROS output or exit
evidence fail closed; absent post-run evidence never blocks launch itself.

Run the existing regression commands below with `test_c8_run` added to the Gateway
module list. Only `c8_agent_owner.py`, new `c8_run.py`, new `test_c8_run.py` and this
runbook changed. The Gateway, Compose, `c8-agent.sh`, MQTT/Agent execution and
disabled templates remain unchanged. Commit metadata is reported separately.

## Previous observation continuation verification (2026-10-26)

**367 tests passed; 18 dependency-blocked tests were not verified here.**
No assertion failures occurred in runnable tests. Full discovery was attempted:
Gateway `test_transport` could not import Paho (13 tests), and C7's five
`ReadinessTests` errored on the same missing dependency. No dependency was fetched,
installed, or faked to claim a pass. The original 371-test baseline above is
historical and is not this continuation's result.

| Suite | This continuation |
| --- | --- |
| Gateway excluding Paho transport | 101 passed, including 17 existing C8 + 14 new observation/recovery tests |
| Operations | 195 passed |
| Actual isolated Agent source with injected ROS | 14 passed |
| C7 Mock session/state/entrypoint | 30 passed; 5 Paho readiness tests blocked |
| Broker offline checks | 27 passed |
| Gateway Paho transport | 13 blocked by absent pinned Paho |

The 14 new tests simulate pidfd exit/timeout/poll error/owner replacement, held
and stale locks, zombies, snapshots with wrong identity/scope/freshness/readiness,
conflicting paths, real temporary SQLite ACK/non-ACK states, namespace/result
conflicts, pending WAL refusal, byte-for-byte read-only inspection, exact Docker
exit metadata and cleanup preserving the original execution failure. No robot
process, service, socket or private runtime file is used.

Runnable regression commands in this host's dependency set:

```sh
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=ros2_ws/src/robot_mqtt_gateway:ros2_ws/src/robot_mqtt_gateway/test python3 -B -m unittest test_c8 test_c8_observation test_config_and_ros test_deployment test_engine test_journal test_protocol
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=ops python3 -B -m unittest discover -s ops/tests
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=ros2_ws/src/robot_agent python3 -B -m unittest discover -s ros2_ws/src/robot_agent/test -p test_isolated_wait_agent.py
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=ros2_ws/src/robot_mqtt_gateway:ops/mqtt/tests python3 -B -m unittest test_mock_robot.SessionTests test_mock_robot.StateAndEntrypointTests
PYTHONDONTWRITEBYTECODE=1 python3 -B -m unittest discover -s ops/mqtt/broker/tests
```

Python 3.10 AST compatibility, shell syntax, YAML parsing, disabled example and
no-restart assertions, canonical contract/schema identity against the baseline,
and `git diff --check` also passed. Docker/Compose rendering was not invoked in
this continuation. `c8_preflight.py`, Gateway Engine/journal/protocol, Agent
execution and tracked external-config templates remain unchanged.

Continuation changes: `c8_agent_owner.py` (bounded owned exit), new
`c8_observe.py` and Gateway `observation.py` (pure local inspection), Gateway
`__main__.py` (opt-in snapshot and failure-preserving cleanup), C8 Compose command
(opt into snapshot), focused tests and this runbook. No extra execution phase or
command is added to the one-exchange test.

Original baseline changed files (historical, all under this repository):

- `robot_mqtt_gateway/robot_mqtt_gateway/`: `config.py`, `engine.py`, `__main__.py`.
- `robot_mqtt_gateway/test/`: `helpers.py`, `test_engine.py`, new `test_c8.py`.
- `robot_agent/`: `robot_agent/wait_only_test_node.py`, `test/test_isolated_wait_agent.py`.
- `ops/mqtt/`: `README.md`, new `C8-WAIT-GATEWAY.md`, `c8-agent.sh`,
  `c8_agent_owner.py`, `c8_preflight.py`, `compose.c8.yaml`,
  `cyclonedds.c8.xml`, `gateway.c8.json.example`.

Package paths above are relative to `ros2_ws/src/`. No contract/schema, C6 broker,
C7 Mock/evidence/state, historical WSS/G4, Docker image source, FULL/MINIMAL planner
or existing container/network configuration was changed.

## Attempt 2 follow-up (4/4/4)

See [C8-ATTEMPT2-REPAIR.md](C8-ATTEMPT2-REPAIR.md) for the actual Robot evidence,
proven forced-cleanup explanation for exit 137, missing original exception,
focused repair and current minimal stopped-container deployment procedure.
Both 3/3/3 and 4/4/4 are consumed; neither may be reused. The deployment procedure
below is historical and is superseded by that handoff for the current repair.

## Failed attempt 3/3/3: startup repair (2026-10-27)

Pi evidence remains untouched at
`/home/hsmibot/c8-live-20261027-08c66a0456e0`. Backend evidence is coordinator-held
at `/private/tmp/hsmibot-c8-live-ra2cu_lk` on the Mac and was not inspected here.
The coordinator reports zero COMMAND publications and cancellation of all three
IDs. **Command/workflow/step tuple 3/3/3 is consumed; never reuse it. No retry.**

The Gateway exited 2 at `2026-10-27T06:29:27.105334121Z`, before readiness:
`AMENT_TRACE_SETUP_FILES: parameter not set`. Its entrypoint enabled nounset
before sourcing Humble setup, which reads optional unset variables. The repair
disables only nounset around that source operation, retaining errexit and
restoring nounset before the Python exec.

`run.json` records `LAUNCH_OR_OBSERVATION_FAILED`, null Gateway start/instance,
and GATEWAY_STOP_OR_EXIT, AGENT_DOWN, OBSERVER and AGENT_SUPERVISOR cleanup failures.
`owners.json` is absent because the launcher required the Gateway still running
before recording its actual start time. It now captures a matching fresh launch
and owners before that readiness check, collects its logs even after early exit,
and skips an unnecessary stop request when already exited. A nonzero Gateway
exit still fails strict exit validation; even an early exit 0 cannot pass launch.
Failed Agent-down stdout/stderr are retained as `agent-down.log` for the next run.

The original Agent log has a launch and readiness message, but no supervisor reap;
the observer log has no exit-confirmed event. Those missing historical records
cannot be reconstructed. The retained ROS container is now idle, which is not
proof of that run's cleanup. Source inspection found a shutdown hazard: replacing
rclpy's signal handler while using unbounded idle `spin()` can prevent Python
SIGTERM handling from waking the DDS wait. The WAIT-only entrypoint now uses
`spin_once(timeout_sec=0.1)`, preserving worker drain, node destruction and ROS
shutdown without adding timers or any hardware path. This fixes the concrete
unbounded wait; the failed records alone do not prove its exact historical cause.

Focused verification: 3 shell entrypoint regressions, 16 launcher/collector
checks, 1 existing Agent lock/SIGTERM check, and 15 isolated Agent checks passed
(35 total). The actual retained Humble setup also passed with
AMENT_TRACE_SETUP_FILES unset and errexit/nounset restored, without ROS init.
No image rebuild, container replacement, source restaging or new runtime occurred.

### Prepared rebuild/replacement — execute only with Docker lifecycle approval

Run from the repository at the reported fix commit. These commands preserve the
existing external C8 config/authority/credentials/journal and failed evidence.
They restage only the changed WAIT entrypoint, rebuild the existing ARM64 image,
and recreate only the stopped Gateway. The disposable `--help` probe exercises
the **actual image entrypoint**, with no mounts/network or configured runtime.
Keep the existing config disabled; its canceled tuple is not admission for a new
attempt. A fresh Backend-owned tuple and renewed authority are separate live gates.

```sh
set -eu
cd /home/hsmibot/GFA26SE22-HSMIBot
: "${C8_FIX_COMMIT:?reported repair commit SHA}"
test "$(git rev-parse HEAD)" = "$C8_FIX_COMMIT"
export HSMIBOT_ROS_BASE_IMAGE=ros:humble-ros-base-jammy@sha256:49472ce5ac155365329a6366ea332610efcdb613de73c802299ac7bc6cd4454d
export HSMIBOT_C8_STATE_DIR=/var/lib/hsmibot-c8/journal
export HSMIBOT_C8_CONFIG_FILE=/etc/hsmibot-c8/gateway.json
export HSMIBOT_C8_AUTHORITY_FILE=/etc/hsmibot-c8/authority-review.json
export HSMIBOT_C8_CA_FILE=/srv/hsmibot/c6-broker/tls/ca.pem
export HSMIBOT_C8_PASSWORD_FILE=/etc/hsmibot-c8/robot-password
export HSMIBOT_C8_DDS_FILE="$PWD/ops/mqtt/cyclonedds.c8.xml"
C8_ROS_CONTAINER_ID=f2c56cfbc371135d2699580244b4e389a8a99a62cf0b6cd983c07ccbc42e3747
C8_OLD_GATEWAY_ID=b646baf96fc82008641c83752dca96bbe7910b7193ede410cb473907996934d4
test "$(docker inspect --format '{{.Id}} {{.State.Running}} {{.HostConfig.RestartPolicy.Name}}' hsmibot-c8-mqtt-gateway)" = "$C8_OLD_GATEWAY_ID false no"
test "$(docker inspect --format '{{.Id}} {{.State.Running}} {{json .Config.Cmd}}' gfa26se22-hsmibot-ros)" = "$C8_ROS_CONTAINER_ID true [\"sleep\",\"infinity\"]"
docker top "$C8_ROS_CONTAINER_ID" -eo pid,ppid,user,args
# Stop if top contains anything other than sleep infinity; never replace a running owner.
docker image tag "$(docker inspect --format '{{.Image}}' "$C8_OLD_GATEWAY_ID")" hsmibot-robot-mqtt-gateway:c8-before-startup-repair
docker compose -p hsmibot-c8 -f ops/mqtt/compose.c8.yaml --profile c8-wait build robot-mqtt-gateway
test "$(docker image inspect --format '{{.Architecture}}' hsmibot-robot-mqtt-gateway:c8-wait-only)" = arm64
docker run --rm --network none --read-only --cap-drop ALL --security-opt no-new-privileges:true hsmibot-robot-mqtt-gateway:c8-wait-only --help
C8_WAIT_SOURCE=ros2_ws/src/robot_agent/robot_agent/wait_only_test_node.py
C8_WAIT_DEST=/tmp/hsmibot-c8-agent-source/robot_agent/wait_only_test_node.py
docker cp "$C8_WAIT_SOURCE" "$C8_ROS_CONTAINER_ID:$C8_WAIT_DEST"
test "$(sha256sum "$C8_WAIT_SOURCE" | cut -d ' ' -f 1)" = "$(docker exec -u ubuntu "$C8_ROS_CONTAINER_ID" sha256sum "$C8_WAIT_DEST" | cut -d ' ' -f 1)"
test "$(docker inspect --format '{{.Id}} {{.State.Running}} {{.HostConfig.RestartPolicy.Name}}' hsmibot-c8-mqtt-gateway)" = "$C8_OLD_GATEWAY_ID false no"
docker compose -p hsmibot-c8 -f ops/mqtt/compose.c8.yaml --profile c8-wait create --force-recreate --no-build --pull never robot-mqtt-gateway
docker inspect hsmibot-c8-mqtt-gateway --format 'id={{.Id}} image={{.Image}} status={{.State.Status}} pid={{.State.Pid}} restart={{.HostConfig.RestartPolicy.Name}} restarts={{.RestartCount}}'
docker top "$C8_ROS_CONTAINER_ID" -eo pid,ppid,user,args
```

Retain the new full image/container IDs and the old rollback image. Leave the
Gateway CREATED/PID0/restart=no and ROS idle. Do not use the prior UID10001 source
snapshot as a substitute for restaging this changed Agent file. The inspector
itself is unchanged. No live attempt is authorized by these preparation commands.
