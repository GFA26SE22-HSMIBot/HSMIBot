# C6-PREP: Raspberry Pi 5 Mosquitto Broker

Preparation and offline verification only. **No Broker, Gateway, ROS, Nav2 or
hardware was started, no ports opened, no image layers pulled, and Docker runtime
state was not changed.** C5 runtime code and legacy WSS/G4 files are unchanged.
The [integration audit](CONTRACT-AUDIT.md) records protocol limits and prerequisites.

**C6-FIX: startup blocked on this host (2026-10-24).** Actual Docker inspection
found no `172.30.78.0/24` bridge; both existing ROS containers use host networking.
The current Compose network is a template assumption, not a reviewed live DDS
network. Per the requested stop condition, no runtime topology was redesigned.
Do not execute the startup commands below until the
[network blocker and remaining checks](NETWORK-REVIEW.md) are resolved. Passing
offline checks does not clear this gate.

## Image, scope and startup gates

The official image is **Eclipse Mosquitto 2.1.2-alpine**, platform **linux/arm64/v8**:

```text
eclipse-mosquitto:2.1.2-alpine@sha256:fd55f410557f2d2f6f0a543b8d4a8df097e04d717b279fb8c10ed81bb23c2cd2
```

The multiarch index digest is
`sha256:860aeb5d63ce509508f6dcfb2bc8a1c1dd2bc60555b562b45ce90e52d8dabb0f`.
The [image lock](image-lock.json) and raw registry index/ARM64 manifest/config in
[evidence](evidence/) preserve the verification chain. The official-images catalog
listed this tag and arm64v8, with upstream build source commit
`5b74cce8a4fe2a73b57df6c703bfde2cfd535d60`. Metadata was fetched over HTTPS on
2026-10-24; no layer blob, image extraction or Docker pull was used. Offline
`verify_image_pin.py` checks those hashes, platform and version. It does not scan
vulnerabilities, run the binary or prove a live image's behavior.

Compose describes **only** Broker, in project `hsmibot-c6-broker`. It has:

- Profile `broker-staging`, `C6_BROKER_ENABLED=false` by default, restart `no`,
  and pull policy `never`. No systemd/boot automation, build, dependent services,
  host networking, hardware devices, Docker socket or fleet manager.
- UID/GID **1883:1883**, read-only root, all capabilities dropped,
  `no-new-privileges`, 32 PID limit, 0.5 CPU, 256 MiB hard memory and 64 MiB reservation.
- Only TLS 8883, bound on the host to one reviewed Tailscale IPv4 or explicitly
  approved private LAN IPv4. Missing required environment values block rendering.
- A startup guard that verifies config/ACL hashes and accepts exactly the two
  contract users with distinct Argon2id encoded hash records. No dynamic-security,
  include/bridge/plugin config, HTTP, WebSocket or plaintext listener is enabled.
- A single external writable persistent data bind. Config, ACL, scripts, hashes,
  credentials and TLS files are read-only mounts, with host-path auto-creation
  disabled. Image-declared `/mosquitto/log` is masked by small tmpfs; logging uses stdout.
  The image's `EXPOSE 1883` metadata does not publish a port or add a listener here.

## Contract and exact ACL

The authoritative [Backend v1 contract](../../../docs/contracts/mqtt-v1/robot-gateway-mqtt-v1.md)
and [schema](../../../docs/contracts/mqtt-v1/mqtt-v1.schema.json) are unchanged.
Prefix is exactly `hsmibot/v1/robots/hsmibot/`:

| Suffix | Type | `hsmibot-backend-active` | `hsmibot-robot` |
| --- | --- | --- | --- |
| `commands` | COMMAND | publish | subscribe |
| `command-acks` | COMMAND_ACK / RECEIVED | subscribe | publish |
| `step-results` | STEP_RESULT / SUCCEEDED or FAILED | subscribe | publish |
| `result-acks` | RESULT_ACK / ACCEPTED | publish | subscribe |

All other grants are absent. `acl` is byte-identical to C5's ACL template. No
wildcard/client-ID patterns or extra command writer are accepted. No health
principal/topic is created; `$SYS` publication is disabled. Do not give developers,
monitoring tools or diagnostics command-write credentials. A wildcard subscription
must never deliver outside a principal's read grants; do not confuse subscription
acceptance with authorization to publish or receive arbitrary topics.

The listener accepts MQTT **5 only**, maximum QoS **1**, TLS **1.2 minimum** with
TLS 1.3 available in the pinned build, and no anonymous access. `retain_available false`
disconnects clients attempting retained publication. Backend and C5 must still
publish QoS **exactly 1**, retain false, <=4096-byte UTF-8 JSON. Native Mosquitto
configuration permits QoS 0 under max_qos=1 and does not inspect JSON schema or
`expiresAt`; unchanged application checks remain mandatory. MQTT Message Expiry
Interval is honored if supplied, but the current C5 publisher does not supply it.
No new property/expiry protocol was silently imposed on C5 or Backend.

A queued stale JSON command can therefore arrive after reconnect. C5 rejects a
new expired command, accepts only CONDITION/WAIT for one second and retains durable
deduplication. No navigation/motor action is enabled by this Broker. Results may
legitimately be replayed after command expiry to recover RESULT_ACK; transport
queues/PUBACK are never application acceptance or authority.

## DNS, TLS and network plan

Use **one real canonical Broker DNS name** used by both Backend and Gateway.
Inspection found this Pi's name is `hsmibot.tailefcec3.ts.net`, resolving locally
to its `tailscale0` address `100.101.138.78`. Use that FQDN without a trailing dot
as the proposed TLS identity. The leaf certificate must contain that DNS SAN;
no actual deployment certificate was supplied or validated in C6-FIX.
`broker.staging.example` from C5
is a placeholder and is refused. `mosquitto`, a Pi LAN `.local` name, the Tailscale
FQDN and any numeric IP are not interchangeable certificate identities. This
prepared checker intentionally requires DNS names rather than IP literals.

After topology review, use split DNS if needed: the same name resolves to the
Pi's Tailscale address on enrolled Backend laptops and to Broker's dynamically
assigned address through an alias on a separate MQTT Docker network for Gateway.
This target is **not implemented** by the current shared-network template.
Gateway container DNS cannot be assumed to inherit host MagicDNS. Do not disable
hostname checks or use Gateway localhost. If clients must use different names,
obtain a reviewed certificate with every actual SAN and update the checks/configs
explicitly; do not treat an unrelated alias as verified.

Current C5/C6 templates both request **external** `hsmibot-wait-staging`:
Gateway .3, Broker .4 and assumed ROS .2 on **172.30.78.0/24**. Actual inspection
found only `bridge` (172.17.0.0/16), `host` and `none`; the assumed network does
not exist. ROS containers are host-networked. Creating the bridge alone would
not establish DDS discovery. Do not migrate ROS, use host networking for Broker,
or declare the shared-network template ready. The future review must keep Broker
only on MQTT, enroll Gateway's DDS path without changing ROS, and preserve WAIT
source/participant containment. No new fixed addresses were assigned.

Published TCP 8883 must bind to a **Pi-owned** Tailscale address in 100.64.0.0/10.
Alternatively, explicit LAN approval permits a Pi-owned RFC1918 address; set
`C6_BROKER_LAN_APPROVED=true` only for that separately approved deployment.
Public, wildcard, loopback, link-local, IPv6 and the Docker subnet bind addresses
are refused by the preflight. The actual interface assignment cannot be certified
by an offline file check.

Before startup, the network owner must verify all of the following:

1. Tailnet policy permits TCP 8883 only from the enrolled active Backend machine
   and required authorized operator diagnostics to this Pi. Gateway uses its
   internal bridge path. No Tailscale Funnel, router port forwarding, public cloud
   ingress or public reverse proxy exposes 8883.
2. Docker's forwarding/NAT rules also restrict **the actual Broker endpoint:8883**. Do not rely
   solely on UFW or host-IP binding: routed bridge access and Docker DNAT can bypass
   assumptions about host firewall policy. Scope any DOCKER-USER/nftables rules to
   this exact Broker destination/port, allow the reviewed Gateway and approved tailnet/LAN
   path, deny other ingress, and leave legacy/container rules untouched. Agree the
   host's actual firewall backend before applying rules; none were applied here.
3. The separately reviewed MQTT network has no uncontrolled members; DNS resolves to the
   intended endpoints; active Backend and Pi clocks are synchronized. Verify the
   Pi-owned address and public-internet denial before enabling C6.

## Credentials and TLS provisioning — later authorized preparation

Keep every real artifact **outside this Git repository**, e.g. under an operator-
selected `/srv/hsmibot/c6-broker`. Private data/password/key files are uid 1883.
The data directory must be mode **0700**, the hashed password file and unencrypted
server private key **0600**. Public CA/full-chain files may be 0644, never writable
by group/others. Enclosing directories must allow the Broker to read mounted files.
Use a local persistent filesystem with reviewed capacity and reliable writes.

Copy `.env.example` outside Git to a private mode-0600 operator file. Fill the
exact Pi paths and real DNS/interface, leaving `C6_BROKER_ENABLED=false` through
artifact validation. This file stores paths/nonsecret labels, not passwords.
The guard never creates directories, chowns data, generates credentials or starts
other services. `.gitignore` is additional protection, not permission to store
private artifacts inside the checkout; preflight refuses such paths.

Use **Mosquitto 2.1.2's `mosquitto_passwd`**, explicitly `-H argon2id`, on the Pi
or an approved offline provisioning machine. After provision-tool authorization,
interactive commands are:

```sh
umask 077
mosquitto_passwd -H argon2id -c /external/private/passwords hsmibot-backend-active
mosquitto_passwd -H argon2id /external/private/passwords hsmibot-robot
```

Use `-c` only for the first creation: it overwrites existing users. Do not use
`-b`, plaintext passwords in argv/env/history, or `-U` on an already hashed file.
If 2.1.2 is not installed, the approved pinned image contains the utility, which
can be invoked later in an explicitly authorized, network-none, nonprivileged
one-off provisioning container with its entrypoint overridden to the utility;
that is not part of the actions performed by C6-PREP.

Generate distinct high-entropy passwords in a secret manager. Give the active
Backend password to **one enrolled machine/holder**, the Robot password only to
the C5 Gateway's private mode-0600 plaintext password mount (C5 uid 10001).
The Broker stores only encoded hashes. Hash syntax/different salts do not prove
password entropy, different underlying passwords or exclusive credential custody;
verify those provisioning facts separately. Unknown/duplicate users, extra records,
plaintext/legacy hash formats and identical encoded hash records are rejected.

`use_username_as_clientid true` makes the authenticated username the session ID,
so another principal cannot evict Backend by choosing its client ID. It does not
prevent two holders of the same password from repeatedly evicting each other.
Never share active credentials to solve handover. Stop/disable the previous
Backend, confirm disconnect, stop only the enrolled C6 Broker, rotate the Backend
password without `-c`, verify exactly two users, then recreate C6 to mount any
replaced file inode. Preserve the canonical Backend DB, run/step IDs and C5 journal.
Only then give the new enrolled machine the active credential and verify one
Backend session. A reload alone does not evict previously authenticated sessions.

For TLS, use an approved internal CA or the real Tailscale FQDN certificate.
Keep the CA signing key outside both repository and Broker. `server-csr.cnf.example`
is a nonsecret request template: replace both DNS names outside Git. An issuer
must actually honor SAN/serverAuth, validity and chain requirements. Example
operator commands, **not executed here**:

```sh
umask 077
openssl genpkey -algorithm EC -pkeyopt ec_paramgen_curve:P-256 -out /external/private/server.key
openssl req -new -key /external/private/server.key -config /external/server-csr.cnf -out /external/server.csr
```

Get the signed leaf/intermediate chain from the approved issuer; point CERT_FILE
at leaf-first full chain, CA_FILE at the trusted public root bundle, and KEY_FILE
at its matching private key. Never disable TLS verification. Offline validation
checks chain, actual DNS SAN, validity with >24 hours remaining and matching key.
It does not check live revocation, DNS routes, firewall reachability or the live
server's loaded certificate.

Distribute **only public CA certificates**, with SHA256 fingerprints confirmed
out of band, to Gateway and all supported developer platforms. C5 mounts the CA
read-only and retains `CERT_REQUIRED` and hostname checks. Java clients should
import the approved public CA into their dedicated truststore using `keytool
-importcert -alias hsmibot-mqtt-ca -file <ca.pem> -keystore <mqtt-truststore.p12>
-storetype PKCS12`, with interactive prompts, no command-line password. Supply
truststore password/paths using the Backend's approved protected configuration;
do not put credential values in JVM argv, logs or Git. Never distribute server/CA
private keys to developers.

## Portable Backend and unchanged C5 connection settings

`.env.client.example` is a **worksheet** for host/8883, MQTT 5, Backend username,
secret-file/public-CA/truststore paths and exact topic prefix. `C6_CLIENT_*` names
are not invented Spring Boot property bindings. The supplied Backend snapshot
omits its actual configuration/runbook, so map these values to that Backend's
real settings with its owner; confirm its TLS URI syntax and truststore integration.
`MQTT_TOPIC_PREFIX=hsmibot/v1` is explicitly named by the supplied contract.

| Developer platform | Broker location | Client-specific requirement |
| --- | --- | --- |
| macOS / Linux | Raspberry Pi 5 | Actual SAN DNS, approved tailnet/LAN route, platform path to public CA/truststore, secret-manager credential |
| Windows | Same Raspberry Pi 5 | Same DNS/route/CA, Windows paths quoted in PowerShell or IDE settings; no Unix-shell sourcing assumption |

Set JVM timezone UTC through the Backend's supported startup settings. Use the
same canonical Backend DB through laptop handovers. No requirement depends on a
MacBook, local laptop Broker, ROS on the laptop or a shared developer password.

For C5, copy its JSON example outside Git; set `broker_host` to the **same actual
C6_BROKER_TLS_NAME**, port 8883, robot username `hsmibot-robot`, and mount the public
CA/private Robot password as C5 already requires. Keep `client_id` stable, exact
prefix, persistent C5 state and session expiry 86400. Renew C5 authority review
only after actual broker ACL, credential custody and DDS/source enrollment are
verified. C6 does not turn `enabled:true` on in C5 or start its Agent/Gateway.

## Offline checks — safe to repeat without live components

Host-side checker requirements are in `requirements-checks.txt` (PyYAML and
cryptography); these are not added to the official Broker image. Static checks:

```sh
python3 -B ops/mqtt/broker/verify_image_pin.py
python3 -B ops/mqtt/broker/preflight.py
PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover -s ops/mqtt/broker/tests -v
sh -n ops/mqtt/broker/entrypoint.sh
sh -n ops/mqtt/broker/healthcheck.sh
```

On the Pi, after external artifacts exist, use an authorized local account able
to read the uid-1883 files for the read-only deployment check:

```sh
python3 -B ops/mqtt/broker/preflight.py --env-file /external/c6-broker.env
docker compose --env-file /external/c6-broker.env -f ops/mqtt/broker/compose.yaml --profile broker-staging config --quiet
```

These read files/render Compose only; they do not query Docker daemon, parse the
config with a running Mosquitto binary, pull an image, bind/listen or contact a
Broker. Missing placeholders, wrong file ownership, extra credential users,
wrong TLS name/key/chain or broad config are rejected. The example environment
has intentionally empty required values, so use a filled **nonsecret fixture**
only for Compose syntax testing; do not mistake it for provisioned deployment.

## Later controlled startup, readiness, monitoring and rollback

The following steps require the network blocker to be resolved, all live checks
below to be approved, and separate live authorization. They were **not executed**.
They are a Broker-only procedure, not permission to change ROS or create the
currently assumed DDS bridge:

1. Confirm the actual Backend contract bindings/DB, Pi ARM64 platform, certificate
   fingerprints, exclusive credentials, firewall/tailnet policy, reviewed MQTT network,
   state filesystem, owned addresses and backups. Validate external artifacts while
   C6 and C5 remain disabled. Confirm the revised Compose attaches Broker only to
   MQTT and leaves the existing ROS network mode untouched. Inspect the agreed
   network and its members; a missing network blocks startup.
2. Obtain the exact image only after explicit pull approval:

   ```sh
   docker pull --platform linux/arm64 eclipse-mosquitto:2.1.2-alpine@sha256:fd55f410557f2d2f6f0a543b8d4a8df097e04d717b279fb8c10ed81bb23c2cd2
   ```

   Verify the local image ID/digest/version before startup. `pull_policy: never`
   prevents implicit pulls on a start command.
3. After startup approval, explicitly set C6 `ENABLED=true` in the external env
   file, repeat preflight/render checks, and start **only** Broker:

   ```sh
   docker compose --env-file /external/c6-broker.env -f ops/mqtt/broker/compose.yaml --profile broker-staging up -d --no-deps --pull never broker
   ```

4. Read-only inspection/monitoring, after approved startup:

   ```sh
   docker compose --env-file /external/c6-broker.env -f ops/mqtt/broker/compose.yaml --profile broker-staging ps broker
   docker compose --env-file /external/c6-broker.env -f ops/mqtt/broker/compose.yaml --profile broker-staging logs --tail 100 broker
   docker stats --no-stream --format '{{.Name}} {{.CPUPerc}} {{.MemUsage}} {{.PIDs}}'
   df -h /external/persistent/data
   du -sh /external/persistent/data
   ```

   Inspect the Broker's specific container ID for selected `.State.Health.Status`,
   `.State.OOMKilled`, `.RestartCount` and `.Image`; avoid dumping credentials/env.
   Docker health checks PID 1, writable data metadata and LISTEN 8883 via `/proc`,
   with no sockets, identities or MQTT topics. **Healthy is local liveness/listener
   only**, not verified TLS/ACL/Backend acceptance. Logs rotate at 5 MiB ×3; no
   payload debug logging. Check CPU/memory/PID pressure, queue drops, disk/inodes,
   ownership, clock synchronization and certificate expiry. OOM/drop/disk-full or
   unexplained reconnect churn blocks staging; restart is never automatic.
5. Only after network-probe authorization, verify the real SAN endpoint/CA and
   anonymous rejection using the distinct, topic-free probe:

   ```sh
   python3 -B ops/mqtt/broker/readiness.py --env-file /external/c6-broker.env --connect-approved
   ```

   This opens TLS and sends only anonymous MQTT 5 CONNECT, expecting denial. It
   sends no PUBLISH/SUBSCRIBE, real username, password or Will and cannot displace
   either authenticated session. It does **not** prove positive credential ACLs,
   resource limits or application result durability. Without the explicit flag it
   refuses before reading the environment or opening a socket.
6. Under the controlled C5/Backend staging plan, verify the exact positive ACL
   matrix, wrong passwords/principals, same chosen client ID under a different
   principal, QoS 2/retained/protocol-3 rejection and application QoS 0 rejection,
   oversized payload rejection, queue/reconnect bounds, expired-command refusal,
   public-internet denial and one active Backend holder. Use real new Backend IDs
   for any WAIT test; do not send terminal-generated robot commands. Actual E2E
   remains a later approved task, not a C6-PREP claim.
7. Stop/rollback **only** the enrolled C6 service:

   ```sh
   docker compose --env-file /external/c6-broker.env -f ops/mqtt/broker/compose.yaml --profile broker-staging stop broker
   ```

   Preserve Broker data, canonical Backend DB and C5 journal. Before changing the
   pinned version/certs/config, take a stopped consistent backup, record the prior
   Git commit/image and validate backward persistence compatibility. Do not run
   `down -v`, prune, remove orphans, delete the external network or touch legacy
   WSS/G4 services. A rollback can remain **stopped**; only an approved compatible
   version/config may be recreated (`up --no-deps --force-recreate --pull never broker`)
   after repeat validation. Restoring an old transport DB never rolls back Backend
   command identities or Gateway tombstones. No auto-recovery command is provided.

## Resource and persistence settings

| Setting | Prepared limit / behavior |
| --- | --- |
| Payload / full MQTT packet | 4096 / 16384 bytes |
| Outgoing in flight per client | 8 messages / 32768 bytes |
| Offline queued per client | 128 messages / 524288 bytes, first limit wins; QoS 0 not queued |
| Connections | 8 listener limit, exactly 2 authorized principal/session identities |
| Process resources | 0.5 CPU, 256 MiB cgroup hard cap, 64 MiB reservation, 32 PIDs; broker heap cap 64 MiB |
| Transport persistence | Built-in `mosquitto.db`, external data bind, autosave every 5 seconds and graceful stop |
| Session policy | Native MQTT 5 client-requested 86400 seconds; disconnected-client cleanup `1d` |
| Logs / ephemeral mounts | stdout json-file 5 MiB ×3; /tmp 8 MiB; unused image log path masked by 1 MiB tmpfs |

Autosave is periodic, not an fsync transaction for each PUBACK. Queue capacity
exhaustion may drop transport messages. The canonical Backend outbox and C5's
durable result retry/ACK/dedupe logic must recover loss; no fresh command identity
or repeat execution is invented by Broker. Free space/quota must bound the data
filesystem operationally; a bind mount is not itself a disk quota.

## C6-PREP evidence, changed files and remaining conditions

Executed C6 checks: **24 offline tests, zero failures/skips**; registry evidence
hash/platform/version verification; closed config/ACL/Compose inspection; certificate
fixtures covering SAN/CA/key/expiry; mocked TLS anonymous-denial; shell syntax;
Docker Compose **config --quiet** with a disabled, nonsecret `/tmp` fixture. No
real Mosquitto parser, image binary, Docker healthcheck, TLS connection or Broker
ACL exchange was executed. Passing static tests confer no live readiness.

The unchanged C5 MQTT Gateway regression suite also passed **83 tests**, giving
**107 passing tests total, zero failures/skips in the final runs**. Its pinned Paho
2.1.0 dependency was restored under `/tmp/c6-testdeps` after verifying the wheel
SHA256 against PyPI metadata; no host packages or Gateway runtime were installed
or started. The earlier attempt lacked that temporary dependency; the complete
regression rerun passed after restoring it.

C6-PREP changes were confined to `ops/mqtt/broker/`: config/ACL/Compose/startup-health guards,
image lock and three metadata evidence files, `.env`/client/CSR templates,
`preflight.py`, `verify_image_pin.py`, gated `readiness.py`, checker requirements,
offline tests, this runbook and integration audit. C5 and its contract files are
unchanged in C6-PREP. C6-FIX corrects both runbooks and adds the network review;
runtime files remain unchanged. `tructure"` stays untracked and unchanged; one root Git, no submodules
or nested repositories.

Before live startup: actual Pi/DNS/CA/keys and uid-1883 artifacts, exclusive
credentials, approved interface/tailnet/firewall behavior, external network/data
backup/capacity, exact image pull authorization and local image verification,
Backend configuration/provenance confirmation and explicit startup authorization
remain required. C5 additionally retains its existing DDS/WAIT-source authority
review gates; C6 does not claim FULL/MINIMAL readiness.

Focused commits before the runbook commit:

- `91dcb98` — official ARM64 image evidence and contract audit.
- `0ba7988` — disabled TLS-only nonprivileged deployment.
- `de3543b` — offline validation and guarded readiness tests.

Primary references: [official image catalog](https://github.com/docker-library/official-images/blob/master/library/eclipse-mosquitto),
[pinned build source](https://github.com/eclipse-mosquitto/mosquitto/blob/5b74cce8a4fe2a73b57df6c703bfde2cfd535d60/docker/2.1-alpine/Dockerfile),
[2.1.2 release](https://mosquitto.org/blog/2026/02/version-2-1-2-released/),
[Broker configuration](https://mosquitto.org/man/mosquitto-conf-5.html),
[password provisioning](https://mosquitto.org/man/mosquitto_passwd-1.html), and
[offline certificate verification API](https://cryptography.io/en/43.0.0/x509/verification/).
