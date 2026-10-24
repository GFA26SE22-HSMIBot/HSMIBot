# C7 standalone MQTT Mock Robot

Status on 2026-10-24: **GO for offline harness; NO-GO for live C7 until Backend
readiness is confirmed.** No live command, MQTT connection, ROS, Gateway, Robot
Agent, hardware, Docker or bringup was started by this task. The existing healthy
C6-LIVE broker/TLS/ACL is an input supplied by the operator, not re-certified here.

[`mock_robot.py`](mock_robot.py) executes exactly one admitted WAIT, entirely in
Python. It imports the existing C5 `protocol`, `config.private_file` (via transport),
and `MqttTransport`. It never imports the C5 engine, production journal, ROS bridge,
rclpy, Robot Agent or hardware modules. The canonical schema is reused unchanged;
there is no second contract or command publisher.

## Admission, execution, and limits

- Fixed broker `hsmibot.tailefcec3.ts.net:8883`, username `hsmibot-robot`, prefix
  `hsmibot/v1`, robot `hsmibot`. MQTT 5, verified CA and hostname, TLS >=1.2,
  QoS 1, retain false. No insecure TLS option or Last Will.
- Subscribe only to `hsmibot/v1/robots/hsmibot/commands` and
  `hsmibot/v1/robots/hsmibot/result-acks`. Publish only to their canonical
  `command-acks` and `step-results` counterparts. The reused C5 adapter requires
  both QoS 1 SUBACKs, uses manual inbound PUBACK, bounded queues, persistent session
  expiry 86400, cleanStart=false, and bounded reconnect delay 1..5 seconds.
- Three CLI IDs must be the actual committed C4 command/run/step IDs. Canonical
  schemaVersion/robotId, positive 64-bit integer IDs, UTC expiry, exact
  `CONDITION`/`WAIT` and literal JSON integer `duration_seconds:1` are mandatory.
  C5 rejects duplicate keys, unknown fields, boolean/float/string IDs or duration,
  malformed JSON, nonfinite values, payloads over 4096 bytes, and other actions.
  Retained deliveries, QoS !=1, wrong topics/IDs and unexpected ACKs are rejected.
- New commands need more than two seconds before both expiry and session deadline:
  one full monotonic second plus one second for result transit. Wall/monotonic drift
  over 0.5 seconds terminates the session. Rejected commands produce diagnostics
  only, never a wire NACK or manufactured SUCCEEDED.
- Durable admission precedes COMMAND_ACK/RECEIVED. After the ACK is queued, a full
  monotonic second elapses before immutable STEP_RESULT/SUCCEEDED is cached durably
  and queued. Failed ACK queuing never starts the wait. Observed expiry before
  completion stops without success. Every exchanged payload preserves all common
  canonical fields exactly, including integer IDs above JavaScript's safe range.
- Duplicate commands with the same fingerprint re-ACK/replay without restarting
  the timer. A conflicting payload with the same commandId is rejected. Cached
  results retry every two seconds, including after expiry to recover an already
  committed Backend receipt. They remain identical through reconnects. Neither a
  publish return code nor broker PUBACK ends the session: only matching canonical
  RESULT_ACK/ACCEPTED after result publication does.
- Default session timeout is 60 seconds, allowed range 5..120, including connect,
  command wait, execution and application ACK wait. At most one execution and
  256 inbound deliveries are processed. Signal, timeout, clock drift, expiry,
  persistence failure or message limit ends the session. Shutdown disconnects and
  joins the owned Paho loop; network cleanup may add a few seconds. No reconnect
  daemon or automatic restart is installed.

## External state and secret

The state directory defaults to `$HOME/.local/state/hsmibot-c7-mock`; it must be
outside Git, owned by the invoking user, mode 0700, and dedicated to C7. It must
not be a symlink or contain non-C7 files. An exclusive directory lock prevents
concurrent sessions in that directory. The harness never opens a C5 journal.

`command-<actual-commandId>.jsonl` is created exclusively, mode 0600, and fsynced
with the directory **before connecting**. It is both a consumed-command tombstone
and evidence log. Even a startup failure or interrupted wait consumes that ID.
Restart with that commandId fails closed; there is no resume or automatic replay
after process restart. Preserve all files, use the same directory across runs,
and do not delete/move tombstones or select a fresh directory to retry an old ID.
After an uncertain exit, reconcile the original command with the Backend owner;
only a distinct newly committed command may be tested in another one-shot session.
Within a running session, retransmission/reconnect recovery remains automatic.
Keep this state bound to the existing canonical Backend database and fixed broker
namespace. A new/reset database requires an agreed namespace/state transition.

Use persistent local storage with fsync/flock support. Do not use `/tmp` for live
state. Offline tests use disposable `/tmp` state with synthetic IDs only.

The password must already exist outside Git in an owner-only regular file
(typically 0600, owner = invoking user); C5 refuses symlinks, devices and FIFOs.
It contains only the Robot's **plaintext client password** in UTF-8, not a
Mosquitto server password database entry (`username:hash`), hash, JSON or `.env`
assignment. The existing reader accepts at most 1024 bytes, strips trailing LF
characters, and rejects an empty password or remaining LF, CR or NUL. It checks
that no group/other permission bits are set. Do not change Broker credentials or
copy its server password database into this file.
Pass its absolute path, never a plaintext CLI password, shell history value, or
committed config. Use the existing Robot credential unchanged. The CA certificate
path must also be absolute and outside Git. No TLS key is needed by this client.

## Pi setup and exact start/stop commands

Install only the existing pinned Python MQTT dependencies in an external venv.
This needs no colcon, ROS environment, container, sudo, or hardware permissions:

```sh
cd /home/hsmibot/GFA26SE22-HSMIBot
python3 -m venv "$HOME/.local/share/hsmibot-c7-venv"
"$HOME/.local/share/hsmibot-c7-venv/bin/python" -m pip install \
  -r ros2_ws/src/robot_mqtt_gateway/requirements-mqtt.txt
```

Read-only verification for the readiness follow-up found that the documented
venv `/home/hsmibot/.local/share/hsmibot-c7-venv` and its `bin/python` do **not**
currently exist. The commands above are setup instructions, not evidence of an
installed environment. No venv or live state was created by this verification;
offline tests used the existing pinned `/tmp/c7-python` dependencies. The default
live state directory `/home/hsmibot/.local/state/hsmibot-c7-mock` is also absent.
No actual client credential file was opened by this verification; its required
format and checks were verified from the reused C5 implementation.

Before using `--backend-ready`, the Backend owner must confirm the existing C4
implementation is ready with the same canonical MQTT DB, correct numeric Robot
mapping and topic prefix, one active authorized Backend principal, and trust for
this broker. Obtain the actual committed outbox commandId/workflowRunId/stepRunId
and adequate unexpired expiry through Backend's own supported inspection/API.
Coordinate Backend dispatch/retry while the harness is listening; do not invent
IDs, edit DB rows, create a parallel command publisher or use G4 state. Clocks
must be synchronized. ROS, C5 Gateway and all Robot Agents must remain stopped;
the mock is the sole holder using the Robot credential. The readiness flag is
the operator's explicit attestation, not an independent Backend health probe.

In the Pi shell, set these nonsecret variables to the real Backend IDs and
existing external file paths (the `${VAR:?...}` guards deliberately refuse unset
values):

```sh
cd /home/hsmibot/GFA26SE22-HSMIBot
umask 077
PYTHONDONTWRITEBYTECODE=1 "$HOME/.local/share/hsmibot-c7-venv/bin/python" \
  ops/mqtt/mock_robot.py \
  --command-id "${C7_COMMAND_ID:?set actual committed Backend commandId}" \
  --workflow-run-id "${C7_WORKFLOW_RUN_ID:?set actual Backend workflowRunId}" \
  --step-run-id "${C7_STEP_RUN_ID:?set actual Backend stepRunId}" \
  --ca-file "${C7_CA_FILE:?set absolute existing external CA path}" \
  --password-file "${C7_PASSWORD_FILE:?set absolute existing external Robot password-file path}" \
  --state-dir "$HOME/.local/state/hsmibot-c7-mock" \
  --timeout-seconds 60 --backend-ready &
C7_MOCK_PID=$!
```

Wait for `SUBSCRIPTIONS_READY` on stdout with the exact three expected IDs before
coordinating Backend dispatch. `SESSION_CLAIMED` alone is insufficient. Evidence
is also written to the external JSONL file; no shell log/tee file inside Git is
needed. Starting this command is a live connection and is **not authorized by the
offline GO**.

To stop only this owned process from the same shell:

```sh
kill -TERM "$C7_MOCK_PID"
wait "$C7_MOCK_PID"
```

For normal one-shot completion, use `wait "$C7_MOCK_PID"` without `kill`.
Exit codes: 0 matching ACCEPTED; 1 timeout/interruption/session NO-GO;
2 invalid arguments or blocked startup; 70 runtime/persistence failure. SIGTERM
does not fabricate a result or erase state. On SIGKILL/power loss, the durable
tombstone still prevents executing that command on restart.

## Explicit subscription readiness evidence

Baseline `b86a42b` had no explicit subscription readiness event. C7 now emits the
local, nonsecret JSONL event **`SUBSCRIPTIONS_READY`** only when C5 reports both
`connected` and `ready` under its MQTT callback lock. This means a successful
MQTT CONNACK over the hostname-verified TLS connection, followed by the matching
SUBACK granting QoS 1 for **both** exact topics. Both topics are requested in one
SUBSCRIBE packet; its SUBACK must contain two successful QoS 1 grants. Failed
authentication, incomplete grants, either failed grant, or an unrelated SUBACK
does not produce readiness.

The event binds the validated CLI commandId/workflowRunId/stepRunId as JSON
integers. It is emitted once per observed ready connection epoch, before
processing inbound commands, and re-emitted after reconnect only when the new
connection passes the same checks. It contains broker, port, robotId, IDs,
connection_epoch, qos, subscriptions, event and UTC at; no password, secret path
or payload is included. This is a historical connection/subscription snapshot,
not proof that the connection remains up or that Backend has admitted a command.
The IDs express the session's expected binding; actual COMMAND admission still
requires an exact match. `--backend-ready` remains an operator attestation.

The event is fsynced into the same existing evidence/tombstone file before it is
printed to stdout. With the runbook defaults the exact location is:

```text
/home/hsmibot/.local/state/hsmibot-c7-mock/command-<actual-commandId>.jsonl
```

With `--state-dir`, the location is `<state-dir>/command-<actual-commandId>.jsonl`.
No separate readiness file or MQTT readiness topic is created. `SESSION_CLAIMED`
only establishes the durable one-shot claim before connection; it proves neither
TLS/authentication nor subscriptions. Missing readiness means do not dispatch;
preserve the claim even when authentication/subscription setup fails.

## Evidence format — illustrative, not a live capture

Actual evidence is JSONL with UTC `at` on every record. Secrets, passwords and
external secret paths are omitted; rejected raw payloads are never printed.
The integers below illustrate the format only. Live records contain the exact
actual canonical IDs; do not substitute these example numbers into a test.

```jsonl
{"event":"SUBSCRIPTIONS_READY","at":"2026-10-24T12:00:00+00:00","broker":"hsmibot.tailefcec3.ts.net","port":8883,"robotId":"hsmibot","commandId":7001,"workflowRunId":7002,"stepRunId":7003,"connection_epoch":1,"qos":1,"subscriptions":["hsmibot/v1/robots/hsmibot/commands","hsmibot/v1/robots/hsmibot/result-acks"]}
{"event":"COMMAND_ADMITTED","at":"2026-10-24T12:00:00+00:00","fingerprint":"<sha256>","payload":{"schemaVersion":1,"type":"COMMAND","robotId":"hsmibot","commandId":7001,"workflowRunId":7002,"stepRunId":7003,"stepType":"CONDITION","action":"WAIT","input":{"duration_seconds":1},"expiresAt":"2026-10-24T12:00:30Z"}}
{"event":"PUBLISH_QUEUED","at":"2026-10-24T12:00:00+00:00","qos":1,"retain":false,"payload":{"schemaVersion":1,"type":"COMMAND_ACK","robotId":"hsmibot","commandId":7001,"workflowRunId":7002,"stepRunId":7003,"status":"RECEIVED"}}
{"event":"WAIT_STARTED","at":"2026-10-24T12:00:00+00:00","commandId":7001}
{"event":"RESULT_CACHED","at":"2026-10-24T12:00:01+00:00","wait_elapsed_seconds":1.01,"payload":{"schemaVersion":1,"type":"STEP_RESULT","robotId":"hsmibot","commandId":7001,"workflowRunId":7002,"stepRunId":7003,"status":"SUCCEEDED","output":{"duration_seconds":1},"error":null}}
{"event":"PUBLISH_QUEUED","at":"2026-10-24T12:00:01+00:00","qos":1,"retain":false,"payload":{"schemaVersion":1,"type":"STEP_RESULT","robotId":"hsmibot","commandId":7001,"workflowRunId":7002,"stepRunId":7003,"status":"SUCCEEDED","output":{"duration_seconds":1},"error":null}}
{"event":"RESULT_ACK_MATCHED","at":"2026-10-24T12:00:01+00:00","payload":{"schemaVersion":1,"type":"RESULT_ACK","robotId":"hsmibot","commandId":7001,"workflowRunId":7002,"stepRunId":7003,"status":"ACCEPTED"}}
{"event":"SESSION_END","at":"2026-10-24T12:00:01+00:00","outcome":"GO_RESULT_ACK_ACCEPTED","wait_executions":1,"inbound_messages":2}
```

The complete actual log also starts with `SESSION_CLAIMED` containing broker,
namespace and IDs, and may include `DUPLICATE_COMMAND` and constant-code `REJECTED`
events. `PUBLISH_QUEUED` proves local queuing only. Matching ACCEPTED establishes
the contract's Backend receipt. For full C7 E2E GO, attach Backend's supported GET
evidence for the same command/run/step and newly completed StepRun, TaskRun and
WorkflowRun, all SUCCEEDED. Omit API tokens and personal data; preserve IDs.
Missing ACCEPTED, a nonzero exit, or missing Backend confirmation is NO-GO and
requires review of retained C7 state rather than rerunning an old command.

## Offline verification

Executed with Python 3.13 and pinned dependencies isolated in `/tmp/c7-python`:

```sh
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=/tmp/c7-python python3 -m unittest discover -s ops/mqtt/tests -v
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=/tmp/c7-python:ros2_ws/src/robot_mqtt_gateway python3 -m unittest discover -s ros2_ws/src/robot_mqtt_gateway/test
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=/tmp/c7-python:ops python3 -m unittest discover -s ops/tests
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=/tmp/c7-python python3 -m unittest discover -s ops/mqtt/broker/tests
```

Baseline `b86a42b` results: **30 C7 + 83 C5 + 195 operations + 27 broker = 335
tests passed, zero failures/skips**. The readiness follow-up ran **35 C7 + 83 C5
= 118 tests passed, zero failures/skips**, including five new focused readiness
tests using real C5 callbacks with a mocked Paho network client. They verify
negative authentication/SUBACK cases, exact ID/topic binding, once-per-epoch
emission, reconnect gating, durable output without secrets, persistence failure
before command consumption, and readiness preceding a buffered command.
C7 uses injected clocks/transport, actual filesystem
fsync/exclusive locks, and a subprocess that forbids sockets and checks no ROS,
Agent, legacy gateway or production journal modules are imported. C5 regression
exercises actual Paho 2.1.0 APIs with mocked network clients, including TLS hostname
verification, exact subscriptions, QoS/retain and reconnect behavior. Python 3.10
syntax parsing also passes. No live TLS/E2E claim follows from these tests.

Changes are confined to this runbook, the harness and its tests. Broker credentials,
ACL, Compose, C5 production code, ROS and bringup are unchanged. The untracked
`tructure"` and legacy G4 evidence are preserved and unstaged.
