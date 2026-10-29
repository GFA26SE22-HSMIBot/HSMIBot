# C6-PREP integration audit

**C6-FIX correction (2026-10-24):** the shared bridge assumption below was
disproved by actual Docker inspection. Existing ROS containers use `host`, and
`hsmibot-wait-staging` / `172.30.78.0/24` do not exist. C5 integration remains blocked;
see [NETWORK-REVIEW.md](NETWORK-REVIEW.md). No runtime topology, ROS container,
protocol, ACL or C5 execution safeguard was changed to bypass this condition.

**Broker-only follow-up:** C6 now uses one Compose-managed bridge (`mqtt`, default
name `hsmibot-c6-broker_mqtt`) with no fixed container IP or external dependency.
Only Broker is attached; only Pi Tailscale `100.101.138.78:8883` is published.
Intended TLS DNS is `hsmibot.tailefcec3.ts.net`. Broker startup no longer depends
on solving DDS or enabling Gateway. Real certificate/client DNS, assigned
interface, firewall, credentials/artifacts and live approval gates remain.
No Docker network was created and no runtime was started by this follow-up.

**C6-PBKDF2-FIX:** operator-reported disposable tests on the pinned 2.1.2 ARM64
image found Argon2id generation unsupported and PBKDF2-SHA512 generation working.
Provisioning and both validators now require native `$7$210000$...` records with
canonical Base64 64-byte salt/digest fields and exactly the two contract users.
Defaults, salts from older formats, other algorithms/iteration counts and malformed
records are refused. No real password or new hash-generation test is included.
Positive/negative Broker authentication and the exact ACL matrix remain C6-LIVE
requirements; successful generation alone is not authentication evidence.

`healthcheck.sh` inspects only process/listener metadata; `readiness.py` probes
verified TLS plus anonymous denial only. Neither reads password hashes, so both
remain unchanged. `verify_image_pin.py` and registry evidence remain unchanged
because the pinned image is unchanged. `deployment.sha256` covers only unchanged
`mosquitto.conf` and `acl`, so its digests remain valid; no tracked digest covers
the changed Python or entrypoint validator. Offline tests exercise both validators.

Baseline is C5 `de844fa` on `feat/mqtt-robot-integration`. All C5 source,
contract snapshots, deployment files and existing WSS/G4 files remain unchanged.

- The supplied schema treats integral floats as integers and allows generic
  date-time offsets; C5 deliberately enforces the stricter integer/UTC prose.
  Broker transport does not validate JSON. No protocol fields/topics change here.
- `max_qos 1` rejects QoS 2, but permits QoS 0. Backend and C5 reject QoS !=1.
  Mosquitto's native configuration cannot enforce a minimum publication QoS or
  application schemas. This preparation does not add a custom authorization plugin.
- Mosquitto cannot read JSON `expiresAt`. MQTT 5 Message Expiry Interval is honored
  when a publisher supplies it, but C5 does not currently attach that property.
  Bounded persistent queues may deliver expired JSON commands after reconnect;
  C5 rejects new expired commands and its journal prevents duplicate execution.
  The only accepted action is one-second WAIT. No motion topic/action is enabled.
  Cached results intentionally remain replayable after expiry to recover RESULT_ACK.
- A single authorized Backend username with `use_username_as_clientid true`
  restricts simultaneous session identity, not possession of its password. Shared
  credentials can cause takeover/reconnect loops and uncontrolled issuers. Only
  two exact principal entries are accepted; exclusive credential custody and the
  Backend handover/rotation procedure remain mandatory external conditions.
- JSON schema v1 included no command NACK, cancellation or health topic (v2 adds CANCEL and TELEMETRY). None is
  added. `$SYS` publication is disabled; health checks use local process/listener
  metadata and a separately approved TLS/anonymous-denial readiness probe.
- Periodic Mosquitto persistence is not a durable application receipt. Backend's
  DB/outbox and Gateway's FULL-sync journal/RESULT_ACK remain authoritative. A broker
  crash can lose its most recent unsaved transport state; application retransmission
  must recover it without changing IDs or rerunning execution.
- C5's `broker.staging.example` is a placeholder, not an issued certificate name.
  A real DNS name must appear in server SAN and resolve on Backend laptops and
  Gateway. Docker DNS aliases, Pi LAN names and Tailscale names are distinct.
  Host port binding restricts published access, but Docker's bridge path/firewall
  behavior must also be verified on the Pi; do not rely on UFW alone.
- C5 still assumes external `hsmibot-wait-staging` (172.30.78.0/24), Gateway .3 and
  ROS .2. C6 originally used .4 there; the Broker-only follow-up removes that
  dependency. Broker has no DDS configuration or robot devices. Existing ROS host
  networking compatibility remains a separate C5 blocker.
- Backend snapshot provenance and linked Backend setup/migration documents were
  not supplied in C5. Confirm those with the Backend owner before real E2E.

The official 2.1.2-alpine tag, source commit, ARM64 manifest/config and immutable
image digest are recorded in `image-lock.json` and `evidence/`. Registry metadata
was read; no image was pulled, Docker daemon accessed, service started, port opened
or hardware contacted. Static checks cannot certify the real broker/TLS/ACL path.
