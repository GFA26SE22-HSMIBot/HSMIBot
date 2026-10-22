# G1_CONNECT_ONLY staging

2026-10-22 update: native ARM64 images are built and import/content verified; see
[build verification and live preparation](g1-g4-build-verification-2026-10-22.md).
Earlier no-build statements below describe the original preparation milestone.
Live runtime remains unexecuted.

Implemented on `feat/robot-ops-bringup`, reviewed and committed as `c397a1a` after
385 offline tests. No image build, container activation, Gateway/ROS runtime,
hardware process or live E2E test is part of this change. The reported Mac/Pi WSS probes and backend V35
startup are supplied context; they do not establish actual Gateway negotiation.

The separate staging entrypoint accepts an authorization with profile
`G1_CONNECT_ONLY`. It uses the installed Gateway node, WSS adapter, session and
SQLite journal. The production entrypoint and production image recipe are
unchanged. The staging image still inherits the guarded production entrypoint
as its default. SB02C keeps its command-enabled policy and sealed exec path.
The additional supported-profiles label does not grant launch authority.

G1 requires these exact flags and identity:

```yaml
robot_id: hsmibot
realtime_enabled: true
commands_enabled: false
upload_enabled: false
map_telemetry_enabled: false
catalog_sync_enabled: false
```

The only accepted endpoint is
`wss://thanhnhs-macbook-pro.tailefcec3.ts.net/api/v1/robot/realtime`, also bound
in the authorization. The real Config validator still rejects malformed URLs,
unknown fields and invalid settings. No TLS verification bypass is introduced.

Authorization has the same closed field set as SB02C, with
`authorize_realtime=true`, `authorize_commands=false`, and
`dds_isolation_reviewed=true`. The exact config bytes' SHA256, robot ID, URL,
nonempty run ID, ROS domain and RMW implementation must match. Expiry must be
UTC and more than 60 seconds but at most 900 seconds away at both validation
and launch. G1 requires `ROS_LOCALHOST_ONLY=1`; SB02C still requires `0`.
Authorization is operator intent in a private file, not a cryptographic grant.

Config and authorization must be canonical, regular, single-link files owned
by UID 1000 with no group/world write permission. The existing token reader
requires a canonical, regular, single-link, same-UID token file without any
group/world permissions; empty, non-ASCII, whitespace-containing and oversized
tokens fail. A canonical CA file is mandatory and must parse with the real SSL
trust loader. Runtime WSS still checks certificate trust, hostname, subprotocol,
identity, token expiry and resume exchange, and rejects redirects.

Dedicated persistent state is fixed at `/var/lib/robot-gateway-g1/state` under
the explicit mount `/var/lib/robot-gateway-g1`. The unchanged production storage
validator requires ext4/xfs/btrfs backing, same-UID mode 0700 state, disjoint
state/media storage, stable mount evidence, and rejects aliases, symlinks,
nested mounts and volatile/overlay state. Provision the mount and `state`
directory before launch. Do not map a production or SB02C source directory to
this destination. Bind source provenance must be reviewed outside the container.
The media mount can be an empty, dedicated, read-only directory.

Gateway still creates `queue.sqlite3` and `realtime.sqlite3`, their WAL/SHM and
lock files in this dedicated state directory. Config explicitly limits each
database's state budget to at most 4 MiB, jobs to 32, realtime records to 128,
and journal work queue to 4. Existing journal capacity and filesystem checks
remain active. These are application limits, not hard filesystem or RSS quotas.

`--verify` imports and validates without constructing the Gateway, initializing
SQLite or opening a socket. `--run` passes a write-sealed config memfd to the
same real console entrypoint. G1 uses a parent supervisor (now shared by the
separately authorized G4 profile); SB02C keeps its exec path. An initial
wall-clock expiry becomes a monotonic deadline so clock rollback cannot extend
the run. Stop signals are polled within one second, including signals arriving
during child creation. At expiry or stop, the parent signals its own Gateway
process group with SIGINT, waits at most 10 seconds, then SIGKILL and a final
5-second wait. It never adopts/signals an unrelated process or deletes state.
Exit 124 means authorization expired; 130 means interrupted; ordinary Gateway
exit status is propagated. Exit 70 with `G1_CLEANUP_UNCONFIRMED` means stop/reap
could not be confirmed and requires container inspection. Hard termination can
leave SQLite WAL recovery work; retain all state and logs.

Existing command safety gates were verified without changing business code:

- `realtime_protocol.command_error` returns `COMMANDS_DISABLED`; the journal
  persists a rejected dispatch/cancel instead of a runnable intent.
- `RealtimeSession.permits` requires the frozen config's `commands_enabled`
  independently of ONLINE, backend `allow_new_steps`, session and fault state.
  Heartbeats therefore report `commands_ready=false` after every resume.
- `RealtimeBridge.tick` holds that session gate across the final publish call.
  Even an injected durable intent cannot publish StepRequest or CancelRequest
  with commands disabled. Command-enabled positive controls still publish.

The normal Gateway constructs command publisher objects and passive Agent
subscriptions; it publishes no commands in G1. It starts no Robot Agent, Nav2,
sensors, motor controllers or other hardware processes. Map bridge creation and
upload transport work remain gated off. Existing non-command protocol traffic,
heartbeats and durable command-rejection events remain possible.

## Offline verification

Result: **385 tests PASS**, including 19 G1 tests and 366 existing ops tests.
Bash syntax, Python 3.10 syntax compatibility and whitespace checks also PASS.
Execution used the available host Python 3.13; target Python 3.10 imports remain
an artifact verification step.

```bash
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=ops:ros2_ws/src/robot_gateway \
  python3 -B -m unittest discover -s ops/tests -v
bash -n ops/container/gateway-staging-entrypoint.sh ops/container/gateway-entrypoint.sh
git diff --check
sha256sum ops/container/gateway-entrypoint.sh 'tructure"'
```

The G1 suite uses the real policy, Config class, token reader, SSL parser,
session/protocol and temporary SQLite journal. Platform/image imports and
mount evidence are simulated; child creation/signals and ROS publishers are
mocked. The real bridge is loaded with a fake String message type, and its
timer callback is invoked directly. No ROS node or Gateway runtime is started.
The fake peer performs two full handshakes, sends a navigation dispatch and
cancel on each connection despite `allow_new_steps=true`, and verifies rejection,
false command readiness and persistence after SQLite reopen. Cleanup tests cover
expiry, graceful and forced stop, a stop during spawn, spawn failure and an
unconfirmed hard stop. Existing ops regression covers SB02C and production
guards/storage. The ROS/WSS/HTTPS integration suites are intentionally not run.

Preserved hashes:

```text
gateway-entrypoint.sh  7268f7c0a781bb35d330ee95862cada44d4f8d4a8fde1af6be04e79fe0c797a7
tructure"             a3d4df27ccadbd4b6f2ef8c56a15f65e1606ee2197b14f7c42ef4a260e9babbd
```

## Proposed live commands — separate approval required; not executed

The [combined G1/G4 runbook](staging-g1-g4-runbook.md) adds exact evidence and
rollback commands for both profiles. G4 preparation does not authorize G1 or G4
activation or change G1's command-disabled policy.

These commands target the Pi. First approve/build/load a separate staging image
with these changes using the existing staging recipe and resolver guards.
Set `G1_IMAGE_ID` to its inspected, immutable full local image ID. There is no
new image ID from this offline task. Attest the installed Gateway sources,
Python 3.10/ARM64 imports and pinned dependencies; an image label alone is not
evidence. Do not overwrite production or use a mutable image tag fallback.

Before approving execution, provision `/etc/robot-ops/g1/gateway.yaml`,
`authorization.json`, `token`, and `ca.pem` from the two G1 examples, all mounted
read-only. Fill a fresh run ID, expiry within 15 minutes and the final YAML's
SHA256. Use owner UID 1000, mode 0600 for config/authorization/token, and a
reviewed CA bundle matching the endpoint certificate. Provision the dedicated
host storage above with UID 1000, mode 0700 state, and the separate empty media
directory. Neither the container name nor the new CID file may already exist.
Confirm the future process/container inventory is still empty of Agent/hardware
peers. Host networking is proposed for the Pi's existing Tailscale route;
localhost-only DDS/domain 199 are additional containment, not authentication.

After those concrete inputs and the live window are approved, the proposed run
command is:

```bash
set -euo pipefail
: "${G1_IMAGE_ID:?Set the approved full local staging image ID}"
[[ "$G1_IMAGE_ID" =~ ^sha256:[0-9a-f]{64}$ ]]
docker --host unix:///var/run/docker.sock run --detach \
  --name hsmibot-g1-connect-only \
  --cidfile /var/lib/robot-gateway-g1/gateway.cid \
  --pull=never --restart=no --stop-signal=SIGTERM --stop-timeout=20 \
  --user 1000:1000 --network=host --ipc=private \
  --read-only --tmpfs /tmp:rw,nosuid,nodev,size=64m \
  --cap-drop=ALL --security-opt=no-new-privileges \
  --cpus=0.5 --pids-limit=128 \
  --log-driver=json-file --log-opt=max-size=5m --log-opt=max-file=2 \
  --env ROS_DOMAIN_ID=199 --env RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  --env ROS_LOCALHOST_ONLY=1 --env ROS_HOME=/tmp/ros \
  --mount type=bind,source=/etc/robot-ops/g1,target=/etc/robot-ops/g1,readonly \
  --mount type=bind,source=/var/lib/robot-gateway-g1,target=/var/lib/robot-gateway-g1 \
  --mount type=bind,source=/var/lib/robot-gateway-g1-media,target=/var/lib/robot-gateway-g1-media,readonly \
  --entrypoint /opt/robot-gateway/staging/gateway-staging-entrypoint.sh \
  "$G1_IMAGE_ID" --run \
  --authorization /etc/robot-ops/g1/authorization.json \
  --config /etc/robot-ops/g1/gateway.yaml \
  --state-mount /var/lib/robot-gateway-g1 \
  --media-mount /var/lib/robot-gateway-g1-media
```

Use the recorded full ID to stop only this container, retaining it and all
SQLite/WAL/log evidence. No `docker rm`, state reset or automatic restart:

```bash
set -euo pipefail
G1_CID=$(cat /var/lib/robot-gateway-g1/gateway.cid)
[[ "$G1_CID" =~ ^[0-9a-f]{64}$ ]]
docker --host unix:///var/run/docker.sock stop --time 20 "$G1_CID"
docker --host unix:///var/run/docker.sock inspect \
  --format '{{.Id}} {{.State.Status}} {{.State.ExitCode}} {{.State.FinishedAt}}' "$G1_CID"
```

Automatic expiry also stops the supervised Gateway; it does not remove the
container. Docker's 20-second stop bound is additional containment. If supervisor
cleanup is unconfirmed, preserve evidence and inspect before any further action.
CPU/PID/queue limits do not establish a RAM bound on a Pi without working memory
cgroups. Actual target imports, DDS behavior, TLS hostname trust, backend G1
negotiation and shutdown under load remain unverified by offline tests.
