# C6-FIX network review — historical integration blocker

**Broker-only follow-up:** the record below describes `1bb4410` and its earlier
templates. Broker now uses its own Compose-managed `mqtt` bridge with dynamic
addressing, publishing only `100.101.138.78:8883`. It no longer requires DDS,
ROS or Gateway enrollment. See the [current Broker-only runbook](README.md) for
its separate live preconditions. The C5/DDS integration blocker below remains;
ROS and C5 were not changed to unblock Broker-only preparation.

Read-only inspection on 2026-10-24, starting from `5a3fb0a` on
`feat/mqtt-robot-integration`, reached the user's explicit stop condition:

> If network separation requires an unsafe change to the existing ROS setup,
> stop and report that blocker instead of forcing a redesign.

The current bridge-based templates cannot enroll the existing host-networked
ROS containers unchanged. Moving those containers to the assumed bridge would
require a network-mode change/recreation, which is outside this task. An
alternative host-to-bridge DDS path has not been reviewed or verified. No such
alternative, host-network Gateway, extra participant or new fixed IP was introduced.
C5/C6 code, tests, Compose and DDS XML remain unchanged; startup is blocked.

## Actual topology and template mismatch

The inspected endpoint was local `default`, `unix:///var/run/docker.sock`;
Docker reports host `hsmibot`, `aarch64`, server 29.8.0.

| Object | Observed state / network |
| --- | --- |
| `bridge` | Driver bridge, 172.17.0.0/16, gateway 172.17.0.1, no attached containers |
| `host` | Driver host, no bridge IPAM |
| `none` | Driver null, no bridge IPAM |
| `gfa26se22-hsmibot-ros` | Exited; network mode `host`; no bridge address |
| `hsmibot-ros` | Exited; network mode `host`; no bridge address |
| Legacy `hsmibot-g4-wait-1s-g4-20261023-c` | Created; network mode `host`; unchanged |
| C5 Gateway / C6 Broker | No deployed containers observed |
| `hsmibot-wait-staging`, 172.30.78.0/24 | Absent |

Thus **172.30.78.0/24 is intended as DDS in C5's template, but is not an actual
ROS/DDS bridge on this daemon**. C5 Compose asks for Gateway .3; its CycloneDDS
XML/domain 78 assumes peers .2/.3. C6 currently asks for Broker .4 on that same
external network and registers the TLS name as an alias. Offline tests validate
this template shape, not its agreement with live Docker metadata.

The eventual target remains Broker on MQTT only, Gateway on MQTT plus a reviewed
DDS path, and ROS retaining its existing network mode. No network name/subnet/IP
for that target is assigned here. A review must establish DDS unicast routing,
advertised locators, participant containment and Gateway interface selection
when MQTT adds another interface; merely creating a network is insufficient.
The current host-network containers are not certified as isolated WAIT Agents.
Do not enroll ordinary ROS/hardware nodes to make discovery pass.

Inspection commands executed, without Docker mutations, process execution inside
containers, or environment/credential dumps:

```sh
docker network ls --no-trunc --format '{{json .}}'
docker container ls --all --no-trunc --format '{{.ID}} {{.Names}} {{.State}} {{.Networks}}'
docker network inspect bridge host none --format '{{.Name}} driver={{.Driver}} internal={{.Internal}} ipam={{json .IPAM.Config}} containers={{json .Containers}}'
docker container inspect gfa26se22-hsmibot-ros hsmibot-ros hsmibot-g4-wait-1s-g4-20261023-c --format 'name={{.Name}} status={{.State.Status}} network_mode={{.HostConfig.NetworkMode}} networks={{json .NetworkSettings.Networks}}'
```

## Real TLS identity and exposure

Tailscale self metadata reported `hsmibot.tailefcec3.ts.net.` and IPv4
`100.101.138.78`; `ip -j -4 address show` confirmed that address on `tailscale0`.
Local `getent ahostsv4 hsmibot.tailefcec3.ts.net` resolved to that same address.
The LAN address was `192.168.1.62` on `wlan0`; **no LAN approval was inferred**.
`ss -H -lnt 'sport = :8883'` returned no listener at inspection time.

Use `hsmibot.tailefcec3.ts.net` (without trailing dot) as the proposed canonical
hostname for Backend and Gateway. Provision a leaf with exactly that actual DNS
SAN, an approved trust chain, serverAuth, valid dates and matching private key.
Keep certificate/key artifacts outside Git; distribute only the public CA to
Gateway and laptop JVM truststores. The Docker service name, LAN name/IP and
localhost are not substitutes for this certificate identity.

For a future separate MQTT bridge, the Broker alias should be this same FQDN,
resolving dynamically to Broker inside Gateway; enrolled laptop DNS should
resolve it to the Pi Tailscale address. Do not assume Docker inherits MagicDNS.
No Gateway exists to verify container DNS and no laptop was inspected. No real
certificate paths were supplied, so the SAN/chain/key check remains pending;
passing generated certificate fixtures is not evidence of a provisioned leaf.

After topology review, set the external environment's TLS name to that FQDN,
bind port 8883 only to the then-verified Pi-owned Tailscale IPv4, and retain
`C6_BROKER_LAN_APPROVED=false`. Actual interface assignment does not constitute
access-policy approval. Require tailnet policy for the sole authorized Backend
machine and scoped Docker forwarding rules for the actual Broker endpoint;
verify no public ingress, Funnel, router forwarding or uncontrolled container
path. Local absence of a listener does not verify those firewall properties.
Current empty/default-disabled templates remain unchanged.

## Retained messages, sessions and authority

No protocol/ACL changes are needed or made in this review. The exact four-topic
matrix remains in [the runbook](README.md#contract-and-exact-acl); only
`hsmibot-backend-active` can write commands/result-acks. Robot can write only
command-acks/step-results. No wildcard, monitor identity or extra topic is added.
Username-as-client-ID does not prove exclusive credential custody; one Backend
holder, canonical DB, rotation and old-session disconnection remain prerequisites.

Broker disables retained messages globally. Gateway requests no retained replay,
preserves/rejects retained deliveries and publishes only QoS 1/nonretained ACKs
and results. Persistent sessions last 86400 seconds; broker offline queues are
bounded to 128 messages/524288 bytes per client. Queuing does not authorize
execution or understand JSON `expiresAt`. A nonexpired queued WAIT can still be
accepted if all application authority/graph checks pass; reconnect is not a new
approval and does not bypass those checks.

Gateway checks authority and expiry before accepting a new command and again
after durable dispatch intent, before ROS publication. Its persistent journal
prevents duplicate execution; ambiguous restart intent is not retried. Expired
new commands are discarded. Cached results may be replayed after expiry for
application RESULT_ACK recovery, without rerunning WAIT. No motion action is
accepted. Clock synchronization, persistent journal/namespace continuity and
the externally verified DDS/Backend authority review remain mandatory.

## Offline verification and remaining gate

Executed on the unchanged implementation:

- C6: 24 offline tests passed; C5: 83 passed; **107 total, no failures/skips**.
  Coverage includes SAN/chain/key/expiry fixtures, exact ACL, retained messages,
  expired/unauthorized commands, reconnect buffering, durable dedupe and restart.
- Image evidence hash/platform/version check and static preflight passed;
  preflight explicitly reports `live_ready:false` and `network_tested:false`.
- Both Compose files rendered with `config --quiet`, disabled nonsecret path
  fixtures, and their explicit profiles. Shell syntax checks passed.
- No real Mosquitto parser, TLS/MQTT connection, Backend exchange or ROS graph
  validation was run. Read-only Docker/DNS/interface inspection is separate from
  offline syntax tests and does not establish live readiness.

The Broker-only start/inspect/anonymous-denial/stop/rollback procedure is retained
in [the existing runbook](README.md#later-controlled-startup-readiness-monitoring-and-rollback),
behind this gate. Its instruction to create the assumed DDS bridge was removed.
No network, container, image, port, ROS state or legacy G4 evidence was modified.
The untracked `tructure"` has SHA256
`a3d4df27ccadbd4b6f2ef8c56a15f65e1606ee2197b14f7c42ef4a260e9babbd`.

Before live startup, obtain a reviewed DDS topology that preserves ROS, implement
and statically verify separate MQTT attachment, validate the actual certificate
and DNS from both clients, approve exposure/firewall policy, provision exclusive
credentials and persistent artifacts, obtain the pinned image under separate
pull approval and verify it locally,
and obtain explicit live-start authorization. Until then keep Broker and Gateway
disabled; do not mark C6-FIX integration, FULL or MINIMAL ready.
