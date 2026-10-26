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
error text, trimmed/bounded to the v1 limit of 256 Unicode code points; MQTT
failure output is null. Arbitrary errors are not printed in Gateway diagnostics.
Gateway-generated uncertainty/timeout errors are explicit failures, never claims
that the Agent completed. Late/duplicate results cannot replace a cached outcome.

## Exact contracts and ownership

Canonical sources: [MQTT v1 contract](../../docs/contracts/mqtt-v1/robot-gateway-mqtt-v1.md)
and [schema](../../docs/contracts/mqtt-v1/mqtt-v1.schema.json), unchanged byte-for-byte.

| Topic under `hsmibot/v1/robots/hsmibot/` | Gateway operation |
| --- | --- |
| `commands` | Subscribe COMMAND, only CONDITION/WAIT, `input:{"duration_seconds":1}` |
| `command-acks` | Publish COMMAND_ACK, `status:"RECEIVED"` after durable receipt |
| `step-results` | Publish actual mapped STEP_RESULT, SUCCEEDED or FAILED, durable before publication |
| `result-acks` | Subscribe RESULT_ACK, `status:"ACCEPTED"`; commit before inbound PUBACK |

Every message preserves integer `commandId`, `workflowRunId`, `stepRunId`, plus
schemaVersion 1 and robotId `hsmibot`. ROS uses the existing five-field request
`workflow_id,step_id,type,action,params`; private ROS string IDs are stored in the
journal, including a random step suffix. Actual Agent result fields are
`workflow_id,step_id,status,output,error`. No new ROS message type is introduced.

Duplicates re-ACK and replay the identical cached result as specified by v1;
they never execute again. Expired new, malformed, unsupported, wrong-scope or
unauthorized commands receive no application ACK/result. Conflicting reuse is
rejected. ACKED tombstones survive forever. Lost RESULT_ACK retries keep identical
payloads through reconnect/restart; ambiguous restart intent is never rerun.

Use the existing robot principal `hsmibot-robot`, TLS hostname
`hsmibot.tailefcec3.ts.net:8883`, prefix `hsmibot/v1`, and the same canonical Backend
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
| RESULT_ACK received and committed | `Engine.receive` validates the exact v1 RESULT_ACK, then `Journal.acknowledge` checks all three IDs and existing result and commits `ACKED` before inbound PUBACK. New `c8_observe.py acked` inspects this state after stop without constructing a writer or recovery Engine. The schema does not retain the original ACK envelope, timestamp or MQTT principal. Backend outbound ACK evidence must be matched live. |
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
: "${C8_WORKFLOW_RUN_ID:?actual Backend workflowRunId}"
: "${C8_STEP_RUN_ID:?actual Backend stepRunId}"
export HSMIBOT_C8_CA_FILE HSMIBOT_C8_PASSWORD_FILE HSMIBOT_ROS_BASE_IMAGE
export C8_COMMAND_ID C8_WORKFLOW_RUN_ID C8_STEP_RUN_ID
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
    ('C8_COMMAND_ID', 'C8_WORKFLOW_RUN_ID', 'C8_STEP_RUN_ID')]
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
`expected_command_ids:[commandId,workflowRunId,stepRunId]` as JSON integers, and only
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

1. Backend coordinator confirms the same canonical database and healthy C6,
   stops the C7 Mock, verifies its disconnect and sole robot identity, and provides
   a **new committed** command/run/step tuple. Coordinate supported Backend
   dispatch/retry so the command is still unexpired after Gateway subscriptions
   and DDS are ready. More than two seconds must remain for WAIT plus transit.
   Backend API/outbox coordination is external to this Robot repo; do not invent
   an endpoint, edit DB rows or publish a terminal-generated MQTT COMMAND.
2. Stage only the tracked, pure WAIT import closure and helpers in the retained ROS
   container's `/tmp`; no adapters, ignored files or installed/historical Agent source
   are copied or overwritten. After the benign
   PID1 gate above, start only the owned container if it is still stopped:

   ```sh
   (
   set -euo pipefail
   export C8_SOURCE_STAGE="$(mktemp -d /tmp/hsmibot-c8-source.XXXXXX)"
   git archive --format=tar HEAD:ros2_ws/src/robot_agent robot_agent/__init__.py robot_agent/models.py robot_agent/registry.py robot_agent/dispatcher.py robot_agent/request_pipeline.py robot_agent/isolated_wait.py robot_agent/wait_only_test_node.py robot_agent/steps/__init__.py robot_agent/steps/base.py robot_agent/steps/condition.py | tar -x -C "$C8_SOURCE_STAGE"
   chmod -R a+rX "$C8_SOURCE_STAGE"
   docker cp "$C8_SOURCE_STAGE/." gfa26se22-hsmibot-ros:/tmp/hsmibot-c8-agent-source
   docker cp ops/mqtt/c8-agent.sh gfa26se22-hsmibot-ros:/tmp/hsmibot-c8-agent.sh
   docker cp ops/mqtt/c8_agent_owner.py gfa26se22-hsmibot-ros:/tmp/hsmibot-c8-agent-owner.py
   docker cp ops/mqtt/cyclonedds.c8.xml gfa26se22-hsmibot-ros:/tmp/hsmibot-c8-cyclonedds.xml
   docker start gfa26se22-hsmibot-ros
   )
   ```

   Keep a record that C8 started this previously stopped container. Confirm source
   ownership/readability; do not start a second copy or overwrite active staging.
   In a dedicated terminal, run only the approved WAIT entrypoint (90-second hard
   bound inside the container, SIGTERM then five-second kill fallback):

   ```sh
   docker exec -u ubuntu -e HSMIBOT_C8_LIVE_APPROVED=YES -e ROS_DOMAIN_ID=78 -e ROS_LOCALHOST_ONLY=0 -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp -e CYCLONEDDS_URI=file:///tmp/hsmibot-c8-cyclonedds.xml gfa26se22-hsmibot-ros timeout --signal=TERM --kill-after=5s 90s bash /tmp/hsmibot-c8-agent.sh
   ```

   Keep that foreground launch's completion status. In the observing operator
   shell, start the read-only pidfd observer once the Agent has started, **before
   any Backend delivery**. `C8_EVIDENCE_DIR` must be a fresh operator-owned 0700
   directory for this run, outside C7; no private credentials are written there:

   ```sh
   : "${C8_EVIDENCE_DIR:?fresh approved C8 evidence directory}"
   docker exec -u ubuntu gfa26se22-hsmibot-ros python3 -B /tmp/hsmibot-c8-agent-owner.py observe --timeout 95 > "$C8_EVIDENCE_DIR/agent-observation.jsonl" &
   C8_AGENT_OBSERVER_JOB=$!
   ```

   Require the observer's first structured event with PID/start; retain these as
   `C8_AGENT_PID`/`C8_AGENT_START`. If startup races observation and no owner is
   verified, abort this attempt and reconcile; do not silently relaunch/retry.
   The retained pidfd also proves natural expiry when the owner file later goes
   stale. A late `status` or `down` cannot reconstruct historical exit evidence.

3. In another terminal, launch the single Gateway and observe status:

   ```sh
   docker compose -p hsmibot-c8 -f ops/mqtt/compose.c8.yaml --profile c8-wait up --no-deps -d robot-mqtt-gateway
   C8_GATEWAY_ID=$(docker inspect --format '{{.Id}}' hsmibot-c8-mqtt-gateway)
   C8_GATEWAY_STARTED_AT=$(docker inspect --format '{{.State.StartedAt}}' "$C8_GATEWAY_ID")
   docker cp ops/mqtt/c8_observe.py "$C8_GATEWAY_ID:/tmp/c8-observe.py"
   docker exec -u 10001 "$C8_GATEWAY_ID" python3 -B /tmp/c8-observe.py ready --directory /tmp/c8-observation --ids "$C8_COMMAND_ID" "$C8_WORKFLOW_RUN_ID" "$C8_STEP_RUN_ID"
   ```

   Record full ID/start and retain the returned snapshot `instance` as
   `C8_GATEWAY_INSTANCE`. The observation script is staging tooling, copied only
   into the Gateway tmpfs, and has no launch behavior. Require successful `ready`
   after the five-second reporting interval and a verified Agent observer event;
   then recheck `ready` with `--instance "$C8_GATEWAY_INSTANCE"` immediately before
   coordinating Backend delivery. Bound observation by the single 60-second
   acceptance window; sampling status is not a robot-command retry. A changed ID,
   start time, instance, stale/missing evidence or an ownership conflict is NO-GO.
   Pin the retained ROS container ID as well; verify it is unchanged for exec/stop.
   These are local observations, not authorization/evidence of execution. Do
   not leave `ros2` CLI/daemon participants in this graph; an extra node blocks it.
4. Backend supplies the sole command. Capture Backend COMMAND, Gateway durable
   receipt/COMMAND_ACK, Agent accepted private ROS IDs, **actual Agent StepResult**,
   Gateway's local `ROS_WAIT_RESULT_ACCEPTED` snapshot (from its existing subscriber,
   no extra DDS observer), corresponding immutable MQTT result, matching Backend RESULT_ACK and canonical
   Backend GET evidence for the same StepRun/TaskRun/WorkflowRun SUCCEEDED. Review
   only new C8 journal/evidence under live authorization. Capture accepted Agent
   WAIT success fields through the existing Gateway subscriber's correlated event
   and compare them to the durable result/private ROS IDs; stdout alone cannot
   establish execution. Neither raw ROS nor raw ACK envelopes are durably archived
   by this journal. Its ACKED result is mapped MQTT data, not a packet capture.
   C8 journal must end ACKED, confirmed by the read-only inspector **after stop**;
   PUBACK, request publication or `mqtt_connected` alone are insufficient. Backend
   terminal success does not waive Robot-side ACK/exit evidence.
5. Stop after that one outcome. Use a 60-second overall acceptance window from
   Gateway startup, leaving time before Agent's 90-second limit. Any missing ACK,
   timeout, graph loss, disconnect or uncertain delivery is NO-GO: stop, preserve
   C8 journal/outcome, reconcile with Backend. Never retry the same command by
   deleting state. Offline duplicate/reconnect tests already cover negative cases;
   this first live test contains no deliberate fault injection or second command.

## Owned cleanup and rollback — prepared, NOT executed

Stop ingress first, then send SIGTERM only to the observed Agent PID/start-time
via pidfd. Run all cleanup steps even if an earlier step fails, keeping the first
test failure as the primary failure and recording cleanup failures separately.
The lock is not deleted; stale records never authorize a signal. Never pass a
newly discovered owner identity to replace the one observed for this test.

```sh
# C8_PRIMARY_RC is the acceptance result already retained by the operator;
# initialize it to 0 only if no earlier gate failed. Use a shell without set -e
# for this cleanup block, so both owned stop paths are attempted.
C8_CLEANUP_RC=0
timeout --signal=TERM --kill-after=2s 20s docker stop -t 15 "$C8_GATEWAY_ID" || C8_CLEANUP_RC=2
timeout --signal=TERM --kill-after=2s 20s docker wait "$C8_GATEWAY_ID" > "$C8_EVIDENCE_DIR/gateway-wait.txt" || C8_CLEANUP_RC=2
docker exec -u ubuntu gfa26se22-hsmibot-ros python3 -B /tmp/hsmibot-c8-agent-owner.py down --pid "$C8_AGENT_PID" --start "$C8_AGENT_START" --timeout 10 || C8_CLEANUP_RC=2
wait "$C8_AGENT_OBSERVER_JOB" || C8_CLEANUP_RC=2
```

Require the observer to finish successfully with matching observed/confirmed PID
and start. `down` may find no owner after an already-confirmed natural exit; only
the retained observer can resolve this case. Missing/failed observation remains
NO-GO, even if status returns 2. Retain the Agent foreground launch's status too;
`timeout` status 124/137 marks the acceptance failed/uncertain even when process
exit is proven. If pidfd support is missing, ownership changed or cleanup is
uncertain, do not substitute broad kill/pkill: review and retain the 90-second
bound. A pidfd confirms termination, not successful command completion or worker
cleanup; Backend/result evidence is still mandatory.

Capture only allowlisted Docker fields, never `.Config.Env`. This validates the
owned Gateway's actual terminal state rather than the stop request's status:

```sh
docker inspect --format '{"id":{{json .Id}},"name":{{json .Name}},"started_at":{{json .State.StartedAt}},"finished_at":{{json .State.FinishedAt}},"status":{{json .State.Status}},"running":{{json .State.Running}},"pid":{{json .State.Pid}},"exit_code":{{json .State.ExitCode}},"oom_killed":{{json .State.OOMKilled}},"error":{{json .State.Error}},"restart_count":{{json .RestartCount}}}' "$C8_GATEWAY_ID" > "$C8_EVIDENCE_DIR/gateway-exit.json"
PYTHONPATH=ros2_ws/src/robot_mqtt_gateway python3 -B ops/mqtt/c8_observe.py gateway-exited --metadata-file "$C8_EVIDENCE_DIR/gateway-exit.json" --container-id "$C8_GATEWAY_ID" --started-at "$C8_GATEWAY_STARTED_AT"
```

Missing metadata, restart, nonzero exit, OOM, changed launch identity or wait
timeout is NO-GO. Do not remove/recreate the container to clear this evidence.
After verified Gateway stop, the authorized journal owner (uid 10001) runs this
host-side command with access to the source package and its existing jsonschema
dependency; no container is started just to inspect the journal:

```sh
PYTHONPATH=ros2_ws/src/robot_mqtt_gateway python3 -B ops/mqtt/c8_observe.py acked --directory "$HSMIBOT_C8_STATE_DIR" --namespace 'hsmibot.tailefcec3.ts.net:8883/hsmibot/v1' --ids "$C8_COMMAND_ID" "$C8_WORKFLOW_RUN_ID" "$C8_STEP_RUN_ID"
```

Retain this JSON and successful inspector status, correlate result hash and
private ROS IDs with this run's Backend COMMAND/RESULT_ACK/GET evidence. Verify
the exact namespace against the approved external config. Lack of authorized
host-side uid/dependency access is an inspection blocker; do not chmod/chown the
runtime journal or escalate automatically. The `WAL_PRESENT_REQUIRES_REVIEW` case
needs the separately authorized SQLite-aware inspection described above.
Preserve the original failure and mark any exit/ACK/inspection failure as NO-GO;
cleanup success must never replace a failed acceptance result.

If and only if C8 started this container from the verified stopped baseline and
no other session has adopted it, restore its stopped state:

```sh
docker stop -t 10 gfa26se22-hsmibot-ros
python3 -B ops/mqtt/c8_preflight.py --status
```

Rollback is operational: leave the C8 Gateway stopped/restart disabled; return
external `enabled` to false. Preserve image/container, journal/WAL/tombstones and
new C8 logs for reconciliation; no Compose down, volume removal, Git reset/clean,
credential changes or broker operations. Do not resume the C7 Mock or historical
WSS/G4 runtime as rollback. Source rollback, if later requested, uses a reviewed
`git revert` of the C8 implementation commit while runtimes remain stopped.

## GO / NO-GO and remaining blockers

**GO: C8-PREP source implementation and offline verification. NO-GO: C8-LIVE.**
Essential runtime prerequisites remain **UNVERIFIED**, not READY:

- Controlled live evidence for the same new tuple: fresh owned Gateway readiness,
  Agent pidfd startup/exit, accepted Agent WAIT result, matching Backend
  RESULT_ACK + canonical terminal GET, clean exact-container Gateway exit and
  post-stop durable ACKED inspection. None can be asserted from offline fixtures.
  A nonempty WAL or lack of authorized uid 10001 inspector access blocks that
  inspection; preserve state and obtain the specific owner review above.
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

## Continuation offline verification (2026-10-26)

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
