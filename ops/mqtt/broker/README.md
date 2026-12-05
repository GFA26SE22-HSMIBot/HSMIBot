# Mosquitto Broker — VPS target (current), Raspberry Pi 5 (historical)

## Current target: VPS `hsmibot-vps`

The Broker now runs on the VPS beside the Backend, reachable only over Tailscale:
bind `100.118.254.28:8883`, TLS name `hsmibot-vps.tailefcec3.ts.net`, image
`linux/amd64` digest `sha256:888af343…a8b4` from the same pinned 2.1.2-alpine index
(`image-lock.json`, `evidence/registry-amd64-*.json`, `verify_image_pin.py`).
Topics are `hsmibot/v2/...`; the fire alarm extension adds a fourth principal
`hsmibot-ai-fire` with write access only to `emergency/events`. The Robot principal
gets read access to that one topic. Existing command and telemetry grants stay scoped.
Sections below that mention the Pi address, ARM64 or `/srv/hsmibot/c6-broker` on the
Pi describe the earlier Pi deployment and its evidence.

Operator steps on the VPS (root, artifacts outside Git, e.g. `/srv/hsmibot/broker`):

1. Tailscale admin: enable MagicDNS and HTTPS certificates. The name appears in public
   Certificate Transparency logs.
2. `tailscale cert --cert-file tls/server-chain.pem --key-file tls/server.key hsmibot-vps.tailefcec3.ts.net`,
   then `chown 1883:1883 tls/server.key && chmod 0600 tls/server.key`. Use the system bundle
   `/etc/ssl/certs/ca-certificates.crt` copied to `tls/ca.pem` (0644) as `C6_BROKER_CA_FILE`;
   Robot `ca_file` uses the same public bundle. Renew before the 90-day expiry and restart the Broker.
3. Create three fresh PBKDF2 users (`hsmibot-backend-active`, `hsmibot-robot`,
   `hsmibot-robot-telemetry`) as in the credentials section; do not copy Pi passwords.
4. `docker pull --platform linux/amd64 eclipse-mosquitto:2.1.2-alpine@sha256:888af343ab81912c1f4a88cda46c687a2ce607ed3732754c36d8b8879d17a8b4`,
   copy `.env.example` to a private 0600 file with the artifact paths, run `preflight.py`,
   then start with the Compose command in the startup section.
5. Backend `.env`: `MQTT_URI=ssl://hsmibot-vps.tailefcec3.ts.net:8883`,
   `MQTT_TOPIC_PREFIX=hsmibot/v2/robots/hsmibot` (Backend includes the robot path; the
   Robot appends `/robots/hsmibot` itself). Robot configs (`gateway.full.json`, `telemetry.json`):
   `broker_host` `hsmibot-vps.tailefcec3.ts.net`, `topic_prefix` `hsmibot/v2`, and a **new**
   journal state directory (the namespace changed; never erase the old journal).
6. Stop the Pi Broker only after the VPS Broker passes preflight and readiness.
7. Reboot survival: Compose uses `restart: unless-stopped`, but Docker can only bind the Tailscale address once
   `tailscale0` has it. Add `/etc/systemd/system/docker.service.d/10-wait-tailscale.conf` with
   `After=tailscaled.service`, `Wants=tailscaled.service` and an `ExecStartPre` that waits up to 90 s for
   `100.118.254.28` on `tailscale0` (then starts Docker anyway), followed by `systemctl daemon-reload`.

# C6-PREP: Raspberry Pi 5 Mosquitto Broker (historical)

Preparation and offline verification only. **No Broker, Gateway, ROS, Nav2 or
hardware was started, no ports opened, no image layers pulled, and Docker runtime
state was not changed.** C5 runtime code and legacy WSS/G4 files are unchanged.
The [integration audit](CONTRACT-AUDIT.md) records protocol limits and prerequisites.

**Broker-only preparation:** Compose now owns a dedicated `mqtt` bridge and
requires no ROS/DDS or Gateway network. This supersedes the Broker startup block
recorded in `1bb4410` and the parent C5 runbook; **C5/Gateway remains blocked**.
No network was created during this task. Live startup still requires the explicit
interface, firewall, certificate, credentials and image checks below.
The [earlier network review](NETWORK-REVIEW.md) remains historical evidence.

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

- Profile `broker-staging`, `C6_BROKER_ENABLED=false` by default, restart `unless-stopped`
  (the VPS Broker returns after a reboot; `docker compose stop` keeps it stopped),
  and pull policy `never`. No systemd/boot automation, build, dependent services,
  host networking, hardware devices, Docker socket or fleet manager.
- UID/GID **1883:1883**, read-only root, all capabilities dropped,
  `no-new-privileges`, 32 PID limit, 0.5 CPU, 256 MiB hard memory and 64 MiB reservation.
- Only TLS 8883, published on **100.101.138.78**. The host binding is literal in
  Compose; environment variables cannot broaden it. Missing artifact paths block
  rendering, and the default disabled guard refuses Broker execution.
- A startup guard that verifies config/ACL hashes and accepts exactly the two
  contract users with distinct PBKDF2-HMAC-SHA512 records at exactly 210,000
  iterations. No dynamic-security,
  include/bridge/plugin config, HTTP, WebSocket or plaintext listener is enabled.
- A single external writable persistent data bind. Config, ACL, scripts, hashes,
  credentials and TLS files are read-only mounts, with host-path auto-creation
  disabled. Image-declared `/mosquitto/log` is masked by small tmpfs; logging uses stdout.
  The image's `EXPOSE 1883` metadata does not publish a port or add a listener here.

## Contract and exact ACL

The authoritative [Backend v2 contract](../../../docs/contracts/mqtt-v2/robot-gateway-mqtt-v2.md)
and [schema](../../../docs/contracts/mqtt-v2/mqtt-v2.schema.json) are unchanged.
Prefix is exactly `hsmibot/v2/robots/hsmibot/`:

| Suffix | Type | `hsmibot-backend-active` | `hsmibot-robot` | `hsmibot-robot-telemetry` |
| --- | --- | --- | --- | --- |
| `commands` | COMMAND | publish | subscribe | — |
| `command-acks` | COMMAND_ACK / RECEIVED | subscribe | publish | — |
| `step-results` | STEP_RESULT / SUCCEEDED or FAILED | subscribe | publish | — |
| `result-acks` | RESULT_ACK / ACCEPTED | publish | subscribe | — |
| `cancels` | CANCEL ([extension](../../../docs/contracts/mqtt-v2/robot-gateway-mqtt-v2.md)) | publish | subscribe | — |
| `telemetry` | TELEMETRY, QoS 0 | subscribe | — | publish |

The entrypoint and preflight now require exactly these **three** password records; add the telemetry
record without `-c` as in [the live rollout](../LIVE-CANCEL-TELEMETRY.md). All other grants are absent. `acl` is byte-identical to C5's ACL template. No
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

## DNS, TLS and dedicated Broker network

Compose project `hsmibot-c6-broker` defines one managed bridge, `mqtt` (default
Docker name **hsmibot-c6-broker_mqtt**), with **only Broker** attached. There is
no external network, fixed container IP, custom subnet, DDS peer, network alias,
host networking or dependency on C5. Docker allocates the container address and
subnet during a later authorized `up`; none was allocated here. Do not attach
ROS or Gateway or create `hsmibot-wait-staging`. Existing ROS stays host-networked.
Do not override the project name or use additional Compose override files.

The only published port is **100.101.138.78:8883 -> Broker:8883/tcp**. The native
Mosquitto listener uses `0.0.0.0` **inside its own network namespace** so its dynamic
bridge address can accept TLS; the host publication never uses `0.0.0.0`.
No plaintext 1883, LAN, IPv6 or public host listener is published. Compose,
preflight and entrypoint agree on the fixed Pi address and TLS name. The retained
`C6_BROKER_LAN_APPROVED` worksheet key must be `false`; this deployment has no LAN
opt-in. A different host/IP/name requires a separately reviewed configuration change.

Use **hsmibot.tailefcec3.ts.net** (no trailing dot) as the TLS hostname. Earlier
read-only inspection verified local DNS to **100.101.138.78** on `tailscale0`.
That is historical evidence, not a guarantee the interface/DNS is still valid.
For the Broker-only test, authorized clients on enrolled laptops connect to this
FQDN at 8883. Obtain a certificate with this exact DNS SAN, approved trust chain,
serverAuth, valid dates and matching key. No real certificate was validated here.
Keep hostname verification enabled; `mosquitto`, localhost, a LAN hostname and a
numeric IP are not interchangeable SAN identities.

No Gateway is attached, so container DNS is **not** an acceptance prerequisite
for this Broker-only test. A future Gateway attachment needs its own DNS/DDS
review; no split DNS or bridge alias is implemented by this change. Do not assume
Docker inherits host MagicDNS or that this resolves the C5 execution blocker.

Before live startup, the network owner must verify:

1. `100.101.138.78` is still assigned to the Pi's **tailscale0**, the FQDN resolves
   to that address from the enrolled laptop, and no unintended IPv6/client route
   is selected. Read-only Pi checks include `ip -4 address show dev tailscale0`,
   `getent ahostsv4 hsmibot.tailefcec3.ts.net` and `ss -H -lnt 'sport = :8883'`.
   An address conflict or existing unrelated listener blocks startup.
2. Tailnet policy permits TCP 8883 only from the approved test/active Backend
   machine. No Tailscale Funnel, router forwarding, public proxy or public ingress
   exposes it. Interface assignment alone is not firewall policy approval.
3. Docker forwarding/NAT policy also controls the dynamically allocated Broker
   endpoint. Host-IP binding and UFW alone do not establish bridge isolation.
   Review the actual firewall backend, Docker address pools/routes and network
   membership; prevent direct routed/other-container bypass and subnet overlap
   with the LAN/tailnet. After approved `up`, verify the allocated subnet and
   endpoint against that policy before any acceptance traffic. Stop Broker if
   the allocation/policy is unsuitable; do not change ROS or legacy firewall rules.

## Credentials and TLS provisioning — later authorized preparation

Keep every real artifact **outside this Git repository**, e.g. under an operator-
selected `/srv/hsmibot/c6-broker`. Private data/password/key files are uid 1883.
The data directory must be mode **0700**, the hashed password file and unencrypted
server private key **0600**. Public CA/full-chain files may be 0644, never writable
by group/others. Enclosing directories must allow the Broker to read mounted files.
Use a local persistent filesystem with reviewed capacity and reliable writes.

Copy `.env.example` outside Git to a private mode-0600 operator file. Fill the
exact Pi artifact paths; retain the supplied fixed Pi IP, DNS and LAN=false values,
leaving `C6_BROKER_ENABLED=false` through artifact validation. This file stores
paths/nonsecret labels, not passwords.
The guard never creates directories, chowns data, generates credentials or starts
other services. `.gitignore` is additional protection, not permission to store
private artifacts inside the checkout; preflight refuses such paths.

Use **Mosquitto 2.1.2's `mosquitto_passwd`**, explicitly
`-H sha512-pbkdf2 -I 210000`, on the Pi or an approved offline provisioning machine.
The operator reported that disposable, network-isolated ARM64 tests on the pinned
image failed with `-H argon2id` and succeeded with this PBKDF2 selection. No real
Broker credentials were provisioned and Broker was not started. This offline fix
does not repeat hash generation or prove Broker authentication.

After provision-tool authorization, interactive commands are:

```sh
umask 077
mosquitto_passwd -H sha512-pbkdf2 -I 210000 -c /external/private/passwords hsmibot-backend-active
mosquitto_passwd -H sha512-pbkdf2 -I 210000 /external/private/passwords hsmibot-robot
```

Use `-c` only for the first creation: it overwrites existing users. Do not use
`-b`, plaintext passwords in argv/env/history, or `-U` on an already hashed file.
If 2.1.2 is not installed, the approved pinned image contains the utility, which
can be invoked later in an explicitly authorized, network-none, nonprivileged
one-off provisioning container with its entrypoint overridden to the utility;
that is not part of the actions performed by C6-PREP.

Both Python preflight and the entrypoint require the native record structure
`username:$7$210000$<salt-base64>$<digest-base64>`. Mosquitto 2.1.2 generates a
64-byte salt and 64-byte SHA512 digest, each encoded as 88 standard Base64
characters including final `==`; checks require this canonical padded encoding.
See the [versioned encoder](https://github.com/eclipse-mosquitto/mosquitto/blob/v2.1.2/libcommon/password_common.c)
and [iteration option implementation](https://github.com/eclipse-mosquitto/mosquitto/blob/v2.1.2/apps/mosquitto_passwd/mosquitto_passwd.c).
No older 12-byte salt record is accepted by this deployment policy. Plaintext,
legacy `$6$` SHA512, Argon2id, wrong/missing/noncanonical iteration counts, malformed
Base64, duplicate/unknown users and identical encoded hash records are rejected.
Exactly `hsmibot-backend-active` and `hsmibot-robot` are required, one LF-delimited
record each, with an optional final LF. Do not copy hashes into Git or diagnostic logs.

Generate distinct high-entropy passwords in a secret manager. Give the active
Backend password to **one enrolled machine/holder**, the Robot password only to
the designated Robot client. For Broker-only acceptance, use its approved test
harness's external mode-0600 secret file; for future C5, use the private read-only
plaintext password mount (C5 uid 10001). Never connect both clients concurrently.
The Broker stores only encoded hashes. Hash syntax/different salts do not prove
password entropy, different underlying passwords or exclusive credential custody;
verify those provisioning facts separately. Unknown/duplicate users, extra records,
plaintext/legacy hash formats and identical encoded hash records are rejected.

`use_username_as_clientid true` makes the authenticated username the session ID,
so another principal cannot evict Backend by choosing its client ID. It does not
prevent two holders of the same password from repeatedly evicting each other.
Never share active credentials to solve handover. Stop/disable the previous
Backend, confirm disconnect, stop only the enrolled C6 Broker, rotate the Backend
password interactively with `-H sha512-pbkdf2 -I 210000` and **without `-c`**,
verify exactly two users, then recreate C6 to mount any
replaced file inode. Preserve the canonical Backend DB, run/step IDs and C5 journal.
Only then give the new enrolled machine the active credential and verify one
Backend session. A reload alone does not evict previously authenticated sessions.

For TLS, use an approved internal CA or the real Tailscale FQDN certificate.
Keep the CA signing key outside both repository and Broker. `server-csr.cnf.example`
is a nonsecret request template: replace both DNS placeholders with
`hsmibot.tailefcec3.ts.net` outside Git. An issuer must actually honor
SAN/serverAuth, validity and chain requirements. Example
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
`MQTT_TOPIC_PREFIX=hsmibot/v2` is explicitly named by the supplied contract.

| Developer platform | Broker location | Client-specific requirement |
| --- | --- | --- |
| macOS / Linux | Raspberry Pi 5 | Actual SAN DNS, approved tailnet route, platform path to public CA/truststore, secret-manager credential |
| Windows | Same Raspberry Pi 5 | Same DNS/route/CA, Windows paths quoted in PowerShell or IDE settings; no Unix-shell sourcing assumption |

Set JVM timezone UTC through the Backend's supported startup settings. Use the
same canonical Backend DB through laptop handovers. No requirement depends on a
MacBook, local laptop Broker, ROS on the laptop or a shared developer password.

For a future C5 integration, Broker hostname/CA/robot credentials and persistent
journal namespace must agree. Do not enable or attach Gateway for this Broker-only
test. Its host-network ROS compatibility and WAIT-only authority/DDS enrollment
remain a separate blocked review; C5 configuration and code are unchanged.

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

The following steps require all Broker-only preconditions and separate live
startup/network-probe authorization. They were **not executed**. No ROS, Gateway,
Backend application or DDS change is needed to start Broker alone:

1. Verify Pi ARM64 platform, assigned Tailscale IP, laptop DNS, certificate chain/
   SAN/key/expiry, exclusive credential custody, firewall/tailnet policy and Docker
   address-pool compatibility. Provision external artifacts and persistence with
   the ownership above; retain `C6_BROKER_ENABLED=false` through preflight and
   Compose rendering. No external Docker bridge needs provisioning. Ensure neither
   an active Backend nor Gateway is connected for isolated ACL acceptance testing.
2. Obtain the exact image only after explicit pull approval:

   ```sh
   docker pull --platform linux/arm64 eclipse-mosquitto:2.1.2-alpine@sha256:fd55f410557f2d2f6f0a543b8d4a8df097e04d717b279fb8c10ed81bb23c2cd2
   ```

   Verify the local image ID/digest/version before startup. `pull_policy: never`
   prevents implicit pulls on a start command.
3. After startup approval, explicitly set `C6_BROKER_ENABLED=true` in the external
   env file, repeat preflight/render checks, and start **only** Broker. This later
   command also creates its project bridge:

   ```sh
   docker compose --env-file /external/c6-broker.env -f ops/mqtt/broker/compose.yaml --profile broker-staging up -d --no-deps --pull never broker
   ```

4. Read-only inspection/monitoring, after approved startup:

   ```sh
   docker compose --env-file /external/c6-broker.env -f ops/mqtt/broker/compose.yaml --profile broker-staging ps broker
   docker compose --env-file /external/c6-broker.env -f ops/mqtt/broker/compose.yaml --profile broker-staging logs --tail 100 broker
   docker network inspect hsmibot-c6-broker_mqtt --format 'ipam={{json .IPAM.Config}} members={{json .Containers}}'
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
   unexplained reconnect churn blocks staging; Docker only restarts a container that already passed these gates.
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
6. Run the [C6-LIVE TLS/ACL acceptance](#c6-live-broker-only-tlsacl-acceptance) below
   under separate network-test authorization. Keep applications disconnected.
   No WAIT, ROS or workflow execution is part of Broker readiness.
7. Stop/rollback **only** the enrolled C6 service:

   ```sh
   docker compose --env-file /external/c6-broker.env -f ops/mqtt/broker/compose.yaml --profile broker-staging stop broker
   ```

   Preserve Broker data, canonical Backend DB and C5 journal. Before changing the
   pinned version/certs/config, take a stopped consistent backup, record the prior
   Git commit/image and validate backward persistence compatibility. Do not run
   `down -v`, prune, remove orphans, delete networks or touch legacy
   WSS/G4 services. A rollback can remain **stopped**; only an approved compatible
   version/config may be recreated (`up --no-deps --force-recreate --pull never broker`)
   after repeat validation. Restoring an old transport DB never rolls back Backend
   command identities or Gateway tombstones. No auto-recovery command is provided.
   Rolling back to `1bb4410` restores the nonexistent external-network dependency;
   leave that revision stopped. Do not create its assumed DDS bridge to restart it.

## C6-LIVE: Broker-only TLS/ACL acceptance

Positive authentication for **both** principals and negative wrong-password/
unauthorized-topic checks are explicit **C6-LIVE acceptance requirements**. A
successful `mosquitto_passwd` hash-generation test or structural file validation
does not prove the running Broker can authenticate those credentials.

These are later **live** tests, not results of the offline suite. The default
`readiness.py` invocation refuses network access; only `--connect-approved` opens
TLS and sends anonymous CONNECT. Run that probe from the enrolled client network
with the CA and external environment available; it validates the real hostname
and anonymous denial, but not positive credentials or topic ACLs.

For authenticated acceptance use an approved MQTT 5 test client/harness that
loads credentials from protected files without printing passwords or placing them
in argv/history. Use **one connection per authenticated username**, multiplexing
publish and subscribe on that connection. Separate CLI pub/sub processes using
the same username can evict each other because username is the session identity.
Only the sole authorized Backend credential holder performs Backend tests; do
not share active credentials or add a diagnostic principal.

With Backend application and Gateway absent, use clean start, session expiry 0,
QoS 1, retain false, no Will, bounded timeouts and an unmistakably invalid JSON
payload such as `c6-broker-acl-probe`. This tests transport authorization without
creating a valid application command. Use only the four exact contract topics;
no health/test topic is granted. End each test session and confirm disconnected
expiry-zero sessions leave no offline subscription/backlog before later use.

| Check | Required observation |
| --- | --- |
| Correct DNS/CA/server certificate | Verified TLS for `hsmibot.tailefcec3.ts.net:8883`; presented leaf/chain matches reviewed certificate |
| Wrong hostname or untrusted CA | TLS verification fails; verification remains enabled |
| Anonymous / wrong password | CONNECT denied; no authenticated session |
| Backend writes commands and result-acks | QoS 1 publication accepted and received by Robot test connection on the exact corresponding read grants |
| Robot writes command-acks and step-results | QoS 1 publication accepted and received by Backend test connection on its corresponding read grants |
| Robot attempts commands/result-acks write; Backend attempts command-acks/step-results write | MQTT 5 publish denial/disconnection and no delivery to authorized reader |
| Read permissions outside each principal's exact two topics | No unauthorized delivery; SUBACK acceptance alone is not proof of read permission |
| Unknown principal, even using Backend client ID | Authentication denied; chosen client ID grants no authority |
| Retained publication, MQTT 3 connection, QoS 2 publication, oversized payload | Refused per broker limits; no retained replay or accepted unauthorized payload |
| Exposure | Approved laptop reaches only Tailscale 8883; unapproved LAN/tailnet/public and routed bridge paths cannot reach Broker |

Record reason codes, allowed/denied delivery and selected redacted logs. Stop on
an unexpected positive grant, retained replay, duplicate credential holder or
connection churn. Do not infer exclusive Backend ownership from different client
IDs. Do not run takeover tests against an active production session. Broker queues
do not understand JSON expiry; application expiry/dedupe checks and real E2E remain
future C5/Backend work. A Broker-only pass never certifies ROS execution/readiness.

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

## PBKDF2 fix offline verification

The password-policy fix passed **27 Broker tests and 83 unchanged C5 regressions:
110 total, zero failures/skips**. The shared corpus contains four valid structural
fixtures and 60 invalid records; Python, host AWK and host BusyBox AWK all agreed.
Tests run only the entrypoint's credential-validation AWK program, never the
entrypoint or Broker. Fixtures contain synthetic bytes, not generated passwords.

Static preflight, unchanged config/ACL deployment digests and image evidence,
offline Compose rendering, shell syntax and default readiness refusal passed.
No image, real credential, Broker process, network or hardware was provisioned.
Health/readiness and image/hash evidence scripts require no algorithm changes;
the [audit](CONTRACT-AUDIT.md) records their scope. Actual positive/negative
authentication and ACL acceptance remain mandatory C6-LIVE work.

## Historical Broker-only network verification

The follow-up passed **26 Broker tests and 83 unchanged C5 regressions: 109 total,
zero failures/skips**. Image evidence verification, static preflight and shell
syntax checks passed. Compose `config --quiet` and JSON rendering passed using
disabled nonsecret fixtures; inspection confirmed one Broker, one managed bridge,
dynamic IPAM, the fixed Tailscale publication and no DDS network reference.
A second render with broad IP/LAN/hostname environment overrides retained the
fixed approved binding and identity. Empty artifact paths still block rendering;
the default readiness probe still refuses before network contact.

These are file/configuration checks and mocked regressions, not a running
Mosquitto parser, Docker healthcheck, real certificate or TLS/ACL connectivity
test. No image, credentials, container or network was provisioned. Only files
under `ops/mqtt/broker/` changed; C5, DDS, Agent, bringup and legacy G4 evidence
remain untouched. `tructure"` remains untracked with unchanged SHA256
`a3d4df27ccadbd4b6f2ef8c56a15f65e1606ee2197b14f7c42ef4a260e9babbd`.

## Historical C6-PREP evidence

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

## Broker-only readiness conditions

Before authorizing live startup, require all of the following:

1. Pi-owned `tailscale0` address `100.101.138.78`, no conflicting 8883 listener,
   and enrolled laptop DNS for `hsmibot.tailefcec3.ts.net` resolving to that IPv4.
2. Approved tailnet/firewall and Docker forwarding/allocation policy, no subnet
   overlap, public/LAN ingress or uncontrolled network membership.
3. Real server SAN/chain/key/expiry validated by external-artifact preflight;
   public CA distributed to the test client with hostname verification enabled.
4. Exactly two protected principal hashes, exclusive Backend credential custody,
   uid-1883 artifact ownership/modes and persistent data backup/capacity.
5. Verified pinned ARM64 image already available locally under pull approval,
   successful static/Compose checks and explicit Broker-only startup authorization.

After approved startup, verify the allocated network/endpoint, local health and
resources, then pass the separately authorized TLS/ACL and exposure tests above.
Only that establishes Broker-only acceptance. C5 DDS/WAIT-source authority gates
remain separate; no FULL/MINIMAL readiness is claimed.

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
