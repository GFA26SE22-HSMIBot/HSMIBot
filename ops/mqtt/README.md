# C5 controlled WAIT-only MQTT Gateway

CANCEL/TELEMETRY extension and the live rollout order (broker, telemetry, Backend, Stage A/B):
[LIVE-CANCEL-TELEMETRY.md](LIVE-CANCEL-TELEMETRY.md).

Current C8 preparation: [real Gateway to isolated ROS WAIT Agent](C8-WAIT-GATEWAY.md).
It reuses this implementation with a separate host/loopback staging profile.
C8-LIVE remains NO-GO pending its explicit preflight gates and separate approval.
The C5 bridge template and historical notes below are retained.

C5 implements the Robot half of the supplied [Backend MQTT v2 contract](../../docs/contracts/mqtt-v2/robot-gateway-mqtt-v2.md).
The independent package is [`robot_mqtt_gateway`](../../ros2_ws/src/robot_mqtt_gateway).
It uses **paho-mqtt 2.1.0**, MQTT 5 over verified TLS/TCP on 8883, and
**jsonschema 4.19.2** with the unchanged Backend schema. All Python dependencies
are pinned in `requirements-mqtt.txt`; offline test dependencies add PyYAML in
`requirements-test.txt`. No old `robot_gateway` runtime is imported.

The templates are disabled. Nothing in this task started Docker, ROS, Gateway,
Broker, Nav2 or hardware. No image was built. FULL/MINIMAL readiness stays false;
C5 does not connect to their offline lifecycle planners.

**C6-FIX deployment blocked (2026-10-24):** read-only Docker inspection found
both existing ROS containers on `host`, and no `hsmibot-wait-staging` network.
The bridge below is an unimplemented template assumption. Do not attach, recreate
or restart ROS to satisfy it. See the [network review](broker/NETWORK-REVIEW.md)
before any staging command; the current C5/C6 Compose files are not cleared for
startup on this host.

## Exact wire contract

All four topics use QoS **1**, retain **false**, UTF-8 JSON <=4096 bytes.
Subscriptions preserve the retain bit and request no retained replay. No Last Will
is configured. Default prefix is `hsmibot/v2`; prefix changes require coordinated
Backend, Gateway and exact ACL changes plus explicit journal namespace transition.

| Exact topic | Gateway role | Exact type / extra fields |
| --- | --- | --- |
| `hsmibot/v2/robots/hsmibot/commands` | subscribe | `COMMAND`, `stepType:"CONDITION"`, `action:"WAIT"`, `input:{"duration_seconds":1}`, `expiresAt` UTC RFC3339 |
| `hsmibot/v2/robots/hsmibot/command-acks` | publish | `COMMAND_ACK`, `status:"RECEIVED"` |
| `hsmibot/v2/robots/hsmibot/step-results` | publish | `STEP_RESULT`, `status:"SUCCEEDED"`, `output:{"duration_seconds":1}`, `error:null`; or `status:"FAILED"`, `output:null`, nonblank `error` <=256 Unicode code points |
| `hsmibot/v2/robots/hsmibot/result-acks` | subscribe | `RESULT_ACK`, `status:"ACCEPTED"` |

Every message also contains **only** `schemaVersion:1`, `type`, `robotId:"hsmibot"`,
`commandId`, `missionId`, `missionStepId`, plus its row's fields. All three IDs are
positive JSON integers <=9223372036854775807, retained as Python/SQLite 64-bit integers.
The schema rejects hardware/other actions. Prose validation additionally rejects
float/bool IDs and duration, duplicate keys, trailing JSON, nonfinite constants,
non-UTC expiry and unknown fields. The [audit notes](../../docs/contracts/mqtt-v2/robot-gateway-mqtt-v2.md)
record schema/prose differences and missing external references without modifying
the supplied Backend files. No NACK, cancel or progress protocol was added.

MQTT PUBACK confirms transport receipt. COMMAND_ACK confirms durable Gateway
receipt. STEP_RESULT is the immutable execution outcome. Only matching RESULT_ACK
retires its pending outbox record; neither publish return code nor PUBACK does so.
Invalid, unauthorized or newly expired commands get no application ACK/result.
A valid accepted command with insufficient time/failed execution produces schema-valid
FAILED before expiry; once expiry is observed, uncertain execution is retained for review.

## Authority and ROS boundary

MQTT does not disclose the publishing principal to a subscriber. The contract's
TLS broker and **verified exact ACL**, exclusive active Backend credentials and
canonical Backend DB are the authority boundary. `acl.contract.example` is the
exact default matrix, not a broker installer. Broker deployment must deny all other
permissions, disable retained messages globally, and use authenticated username
as session identity as required by the Backend contract. A client-chosen ID is
not authorization. Do not share active Backend or Robot credentials.

`authority-review.json.example` records external preconditions. An operator must
verify every assertion, match the broker/robot/topic identities, and set a UTC
expiry within 24 hours. The private review is required for startup and checked
before receipt/dispatch. It supplies no independent command producer, execution
lease or new wire fields. Backend remains responsible for committed DB ownership;
Gateway additionally rejects conflicting command fingerprints and reuse of one
workflow/step tuple under another command ID. No review means no execution.
Backend credential handover must follow the supplied contract, retain the same DB,
and disconnect/rotate the old principal; re-review before resuming C5.

The Gateway publishes only `/robot_agent/step_request` and subscribes to
`/robot_agent/step_result`, using `std_msgs/msg/String` and the existing Agent
pipeline. MQTT numeric IDs map to private ROS string correlation IDs; a stored
random step suffix fences unrelated results. The expected Agent output includes
`action:"WAIT"`, `reason:"DELAY"`, duration 1; the bridge projects only duration onto
MQTT output. Arbitrary Agent errors are replaced with the bounded `WAIT_AGENT_FAILED`
code. Premature success before one monotonic second is rejected.

Before dispatch/result acceptance, discovery must show exactly `/robot_mqtt_gateway`
and `/robot_agent_wait_only_test`, one enrolled request subscriber/result publisher,
one Gateway request publisher, and no `/cmd_vel` endpoints. Missing/extra nodes,
ordinary Agent, CLI publishers or lost discovery block dispatch. Graph names alone
are not authentication: verify the isolated Agent source/entrypoint and enforce the
DDS participant/publisher boundary, using SROS2 security or an equivalently controlled
isolated deployment. Do not attach terminal publishers or hardware-capable nodes.
The Gateway image contains no Robot Agent, motor driver, Nav2 or camera package.

## Network and persistence assumptions

Three separate containers were assumed by the C5 template; only Gateway is
described by this Compose file. These addresses are **not observed deployment
addresses**. C6-FIX found that the existing ROS containers use host networking.

| Container | Example network address | Required configuration |
| --- | --- | --- |
| Existing ROS container, retained | `172.30.78.2` | Explicit isolated WAIT entrypoint only, ROS Humble, domain 78, CycloneDDS |
| New Gateway | `172.30.78.3` | Same external DDS bridge/domain/RMW and reviewed peers |
| Separately managed nonprivileged Broker | e.g. `172.30.78.4` | TLS 8883, exact ACL, separate external password/cert provisioning |

The template expects external `hsmibot-wait-staging` with subnet
`172.30.78.0/24`; neither exists on the inspected Docker daemon. Do not create it
or attach the existing ROS container as a workaround. A future reviewed topology
must retain ROS's existing network mode, separate MQTT from DDS, and verify
Gateway discovery/interface selection before enabling execution.
`cyclonedds.xml.example` supplies unicast peer discovery at .2/.3, participant index
auto bounded to 10, multicast disabled. Permit DDS unicast metatraffic and user
traffic between these peers. Use identical `ROS_DOMAIN_ID=78`, `ROS_LOCALHOST_ONLY=0`,
`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`, and a readable `CYCLONEDDS_URI` in both.
Existing stationary tests also use domain 78: they must not be running in this graph.
If the existing ROS container uses host networking and cannot join this bridge,
this template is blocked until an equivalent reviewed peer topology is agreed;
do not replace the ROS container or assume localhost connectivity.

Broker DNS `broker.staging.example` is a placeholder. Resolve the actual same
certificate-SAN hostname inside Gateway and on the Backend laptop: e.g. Broker's
network alias internally, Pi LAN/tailnet address with published TLS port externally.
Container localhost refers to that container. Certificate chains and hostname
checks remain mandatory. Clocks must be synchronized; Gateway fences new commands
if wall/monotonic drift since startup exceeds 0.5 seconds.

State is an explicit local persistent directory, uid/gid **10001:10001**, mode
**0700**, on a filesystem honoring fsync/flock (not tmpfs or an unreviewed network
filesystem). Private password/review files must be regular files, uid 10001,
mode 0600, mounted read-only. CA is public; private server keys stay at Broker.
No passwords, certificates or private keys are provided in Git.

SQLite WAL plus `synchronous=FULL` commits receipt and one-shot dispatch intent
before ROS publication. Intent is rechecked for expiry/authority/connectivity after
fsync. An exclusive nonblocking file lock spans the instance lifetime. The journal
binds the broker-host/port/topic namespace; changing namespace rejects the old DB.
Receipt/IN_FLIGHT records without results become immutable failure on restart while
still before expiry, otherwise REVIEW. They are never dispatched again.

Results commit before MQTT publication, retry at 0.5/1/2/4/5 seconds (then 5 seconds),
and survive reconnect/restart unchanged. MQTT reconnect backoff is 1..5 seconds,
cleanStart=false, session expiry 86400, with resubscription after every CONNACK;
readiness requires successful QoS 1 SUBACKs for both exact topics. Persistent-session
deliveries arriving before SUBACK are buffered without PUBACK until readiness. Stale connection
packet IDs cannot acknowledge new deliveries. Incoming PUBACK is withheld until
journal processing commits. A full event queue disconnects without acknowledging
unprocessed data and requires operator restart; no unbounded memory queue is used.
Each ROS tick processes at most 16 inbound events and 16 due result retries.

After command expiry, cached results can still recover a lost durable Backend ACK.
After expiry +86400 seconds, retries stop and state becomes UNCONFIRMED for review;
late matching application ACK can still retire it. ACKED records/tombstones remain
forever; they are never automatically evicted. Default 10,000 records/64 MiB limits
fail closed on capacity exhaustion. Back up DB/WAL and preserve the canonical
journal across container/image replacement. Never reset it under the same namespace
or point that namespace at a fresh Backend DB. SIGTERM/interrupt stops ingress,
leaves ambiguous intent durable, and releases only this process's resources.

## Controlled staging runbook — commands not executed here

1. Agree the canonical Backend DB, exact snapshot, active Backend principal and
   real Broker DNS/CA/ACL. Obtain live-start authorization separately. Provision
   the nonprivileged Broker through its owner; verify TLS, wrong-credential rejection,
   retained-message refusal and the exact ACL before filling the authority review.
2. Verify existing ROS source enrollment and DDS containment. Prepare the external
   network/peer files and external state/secret paths with the ownership above.
   Copy the JSON/XML examples outside Git, replace placeholders, verify each review
   assertion and UTC validity, then explicitly set Gateway `enabled:true`.
   All `HSMIBOT_MQTT_*` paths in Compose must be set externally. Select a reviewed
   immutable ARM64 base image digest via `HSMIBOT_ROS_BASE_IMAGE`.
3. Install the pinned requirements into an isolated offline/test environment. An
   offline config shape check (no credentials, journal, ROS or sockets opened) is:

   ```sh
   PYTHONPATH=ros2_ws/src/robot_mqtt_gateway python3 -B -m robot_mqtt_gateway \
     --config ops/mqtt/gateway.staging.json.example --check-config
   ```

4. Only after live approval, start **only** the existing source WAIT Agent in the
   existing ROS container, with the reviewed domain/RMW/peer/security environment.
   Its explicit Python entrypoint is `robot_agent.wait_only_test_node:main`, or
   installed console script `robot_agent_wait_only_test_node` after installed-source
   identity verification. It needs rclpy/std_msgs and the pure Agent source closure.
   Do not run normal `robot_agent_node`, `start_hsmibot.sh`, stationary launch,
   FULL/MINIMAL activation, Nav2 or hardware helpers.
5. Only after live approval, build/review the Gateway image and explicitly launch:

   ```sh
   docker compose -f ops/mqtt/compose.staging.yaml --profile wait-staging build robot-mqtt-gateway
   docker compose -f ops/mqtt/compose.staging.yaml --profile wait-staging up --no-deps -d robot-mqtt-gateway
   ```

   Compose creates only Gateway. Its image defaults to help, has restart `no`,
   no privileges/devices/Docker socket, a read-only root and one state mount. The
   Dockerfile-specific allowlist excludes existing WSS/hardware/private source
   from the build context. No service is enrolled for automatic boot startup.
6. Through Backend's authoritative create/start API, create a **new** one-second
   WAIT run; runtime command/run/step IDs and expiry come exclusively from Backend.
   Never publish terminal-generated commands or reuse synthetic test IDs. Capture
   COMMAND, durable RECEIVED, exact STEP_RESULT, durable ACCEPTED and Backend GET
   proving the new StepRun/TaskRun/WorkflowRun completed. Broker PUBACK is insufficient.
7. Verify duplicate MQTT delivery, duplicate ROS result, dropped RESULT_ACK,
   Broker/Gateway/Backend reconnect/restart, wrong identities/expired/hardware
   commands, and rejected unauthorized command publishers. Prove a single Agent
   dispatch and journal continuity. A first result arriving after expiry remains
   RECONCILING at Backend and UNCONFIRMED/REVIEW locally; reconcile with the Backend
   owner without deleting tombstones or rerunning the command.
8. Stop only the explicitly enrolled C5 Gateway with Compose `stop robot-mqtt-gateway`
   and stop only the owned WAIT Agent process. Preserve the state directory. Review
   unexpected exits, queue overflow, missing authority and clock/graph faults before
   an explicit restart. Local bounded diagnostic counters print every five seconds
   without payloads, secret values or full external exception messages.

## Offline evidence and remaining blockers

The executed offline suites passed **83 Gateway +195 operations +14 isolated Agent
=292 tests**, with **0 failures and 0 skips**. Tests use real SQLite, the actual
packaged Backend schema, actual pinned Paho API objects, fake MQTT clients, fake
ROS endpoints and injected clocks. One test passes through the actual isolated
Agent dispatcher/CONDITION handler with fake ROS and an injected sleep. This is
not live MQTT/ROS integration. The legacy ROS-dependent pytest suites were not run
because pytest/rclpy are unavailable. The Paho wheel was installed only under
`/tmp/c5-python`; host Python/runtime packages were not changed.

Before real E2E: confirm Backend snapshot provenance and missing linked provisioning
runbook; deploy/verify the actual nonprivileged ARM64 Broker/image/ACL/TLS; enroll
exclusive principals and the same canonical DB/journal; verify actual existing ROS
network/DDS security/source identities and synchronized clocks; build/review the
Gateway ARM64 image and state mounts; obtain explicit live authorization; then
capture the controlled exchange. Offline passing tests confer no live authority
or FULL/MINIMAL readiness.

Dependency/API references: [Paho 2.1.0 release](https://pypi.org/project/paho-mqtt/2.1.0/),
[Paho client manual ACK/session API](https://eclipse.dev/paho/files/paho.mqtt.python/html/client.html),
[official ROS ARM64 image tags](https://hub.docker.com/r/arm64v8/ros/), and
[CycloneDDS unicast discovery](https://cyclonedds.io/docs/cyclonedds/latest/config/discovery-config.html).

## Changed files and commits

All C5 files are new. Existing Agent, legacy gateway, maps, navigation,
FULL/MINIMAL planners and their scripts are unchanged.

- `docs/contracts/mqtt-v2/`: `robot-gateway-mqtt-v2.md`,
  `mqtt-v2.schema.json` (byte-identical to Backend) and `snapshot.sha256`.
- `ros2_ws/src/robot_mqtt_gateway/robot_mqtt_gateway/`:
  `__init__.py`, `__main__.py`, `protocol.py`, `config.py`, `journal.py`,
  `engine.py`, `mqtt_transport.py`, `ros_bridge.py`, and exact
  `schema/mqtt-v2.schema.json` copy.
- `ros2_ws/src/robot_mqtt_gateway/`: `setup.py`, `setup.cfg`, `package.xml`,
  `resource/robot_mqtt_gateway`, `requirements-mqtt.txt`, `requirements-test.txt`.
- `ros2_ws/src/robot_mqtt_gateway/test/`: `helpers.py`, `test_protocol.py`,
  `test_journal.py`, `test_engine.py`, `test_transport.py`,
  `test_config_and_ros.py`, `test_deployment.py`.
- `docker/`: `robot-mqtt-gateway.Dockerfile` and its `.dockerignore`.
- `ops/mqtt/`: this `README.md`, `entrypoint.sh`, `compose.staging.yaml`,
  `gateway.staging.json.example`, `authority-review.json.example`,
  `cyclonedds.xml.example`, `acl.contract.example`.

Implementation commits:

- `17c67c0` — supplied Backend contract snapshot and audit.
- `8a63672` — strict validation, authority configuration and durable journal.
- `d551204` — one-shot execution intent and durable result state machine.
- `79ffd49` — pinned MQTT 5/TLS transport and guarded ROS interface.
- `b0f1d01` — persistent-session messages buffered until successful SUBACK.
- Deployment/runbook files are committed together after these implementation commits.

Reproduce tests in an isolated Python environment with `requirements-test.txt` installed:

```sh
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=ros2_ws/src/robot_mqtt_gateway python3 -m unittest discover -s ros2_ws/src/robot_mqtt_gateway/test
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=ops python3 -m unittest discover -s ops/tests
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=ros2_ws/src/robot_agent python3 -m unittest discover -s ros2_ws/src/robot_agent/test -p test_isolated_wait_agent.py
```

Additional verification passed: offline Python wheel build (without dependencies,
network, ROS or Docker), packaged schema/console entrypoint inspection, passive
imports with socket/process creation prohibited, Python 3.10 grammar, shell syntax,
Compose/XML parsing, disabled configuration shape check and unchanged contract
hashes. One root Git repository remains; no submodules/nested Git repositories were
created. The untracked `tructure"` is unchanged and unstaged.
