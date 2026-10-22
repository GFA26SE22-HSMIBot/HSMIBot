# G4_WAIT_1S_ONLY preparation

G4 live update: the old image's authorization grammar rejected the Backend's
prefixed runtime IDs. Use the corrected image and
[final Mac/Pi one-shot procedure](g4-final-one-shot.md). Earlier G4 compatibility
statements below missed that boundary and do not authorize a live attempt.


2026-10-22 update: native ARM64 images are built and import/content verified; see
[build verification and live preparation](g1-g4-build-verification-2026-10-22.md).
Earlier no-build statements below describe the original preparation milestone.
Live runtime remains unexecuted.

G1 was reviewed, reran 385 offline tests, passed credential-pattern and immutable
production launcher checks, and was committed as `c397a1a`. G4 is a separate
opt-in policy on `feat/robot-ops-bringup`. No image, Docker/ROS/Gateway/Agent
runtime, hardware process or live E2E was started for this preparation.

G4 reuses the real Gateway node, WSS transport, negotiation, resume, SQLite
inbox/outbox, ROS bridge and the existing SB02C `WaitOnlyTestAgentNode`, pipeline,
dispatcher and `WaitOnlyTestStep`. Three small default-preserving Gateway factory
methods select staging subclasses; a default admission hook inside the existing
SQLite transaction lets G4 narrow commands. Ordinary Gateway/SB02C dispatch
keeps the existing allowlist. The production launcher and production Dockerfile
are byte-identical. G1 still requires `commands_enabled=false` even if G4 classes
are deliberately given a disabled Config in an offline test.

G4 permits only a `step.dispatch` for the explicitly authorized `workflow_id`
and `step_id`, with exact `type=CONDITION`, `action=WAIT`, and integer
`duration_seconds=1`. Boolean, float and string durations are rejected. Params
may additionally contain the existing WAIT `reason` enum; other params and
payload fields fail. All other actions and every cancel are rejected before ROS
publication. The existing Agent admission guard runs again before its work queue.

The closed G4 authorization extends the G1/SB02C fields with
`authorize_agent=true`, `workflow_id`, `step_id`, and integer `max_executions=1`.
G4 requires realtime and commands true, upload/map/catalog false, robot `hsmibot`,
the exact supplied Mac WSS URL, explicit token/CA files, `ROS_LOCALHOST_ONLY=1`,
and an authorization lifetime greater than 60 and at most 900 seconds. Hash and
DDS environment bindings, real Config/token/TLS checks and pinned production
storage/runtime helpers remain mandatory. The reviewed example uses domain 200;
G1 uses 199. Neither domain is authentication.

Persistent state lives at `/var/lib/robot-gateway-g4/state` under its own
ext4/xfs/btrfs mount, never the G1/production/SB02C source. Queue limits match G1.
G4 stores the run/workflow/step binding in the real realtime journal metadata.
Unbound nonempty journals and a changed binding are rejected. The existing
`executions` table is the single-admission ledger, checked inside the same
transaction that inserts a command. A second message ID, concurrent connection,
reconnect, `NOT_PUBLISHED` decision or restart cannot re-arm it. The Agent also
commits `g4_agent_used` before submitting work and requires a matching durable
Gateway publication intent. This guarantees **at most one execution attempt**;
a crash after claim can yield zero executions and requires manual reconciliation.
There is no automatic retry/reset or claim of exactly-once delivery.

One supervised child hosts both existing ROS nodes on a single executor; no
separate normal Agent process, Nav2, adapters, sensors or motor controllers are
launched. Agent readiness is explicitly confirmed locally only when the actual
Agent registry contains exactly the WAIT handler, the only visible node names
are the Gateway and WAIT-only Agent, and the request/result/cancel endpoint
counts are exactly one. Proof is refreshed every executor iteration, expires
after one second without refresh, and is bounded by both wall and monotonic
authorization expiry. Admission, durable publication preparation and the final
session gate all require readiness. `g4_agent_readiness` logs record the scoped
IDs and boolean proof. Unexpected/missing peers immediately disarm the next
refresh; they are never adopted.

The existing wire schema fixes `agent_readiness` to `UNKNOWN`, so G4 preserves
that field rather than inventing a backend contract. Its real `commands_ready`
heartbeat is false before local readiness and after the admission is consumed
by publication/disconnect/restart. Review local readiness evidence together with
backend heartbeat/session evidence; a WSS connection alone is insufficient.

G4 uses the same sealed-config, monotonic supervisor and bounded process-group
shutdown as G1: stop requested within one second, SIGINT grace 10 seconds,
SIGKILL plus final reap wait 5 seconds. Both ROS nodes and their threads are in
that child. State/WAL files and stopped containers remain as evidence. A hard
stop may require SQLite recovery; a cleanup-unconfirmed exit is not a clean stop.

The separate future artifact recipe is
`docker/robot-gateway-g4-staging.Dockerfile`. It rebuilds the real Gateway with
the optional hooks against the pinned parent/dependencies, includes only the
existing WAIT Agent import closure, and adds the G4 policy/runtime. It inherits
the exact production ENTRYPOINT and inert default CMD. G4 explicitly checks
these additional root-owned immutable files/hooks even in `--verify`; an older
G1/SB02C artifact cannot report G4 verified without them. No image was built.
Existing resolver/build guards and separate artifact approval still apply.

Offline contract tests use fake ROS/executor/transport/process boundaries and
temporary SQLite only. They cover strict action/duration/scope, TLS/token/auth,
readiness loss after durable intent, graph isolation, real WAIT result
correlation, two real session handshakes and reconnect, concurrent admission,
durable Agent claim/crash, restart, state identity, G1 disabled gates and ordinary
Gateway allowlist preservation. The WAIT handler's sleep is mocked; no ROS init
or hardware constructor runs. Shared supervisor tests exercise expiry, stop,
forced cleanup, stop during spawn and spawn failures. Target Python 3.10/ARM64,
ROS discovery/QoS, installed image and backend negotiation remain live checks.

Offline regression result: **408 tests PASS** (385 prior tests plus 23 G4
tests). Credential-pattern review, unchanged production launcher/Dockerfile and
`tructure"` hashes, Python 3.10 syntax, documented Bash/Python syntax, and
whitespace checks also PASS. Test execution uses the available host Python 3.13.

```bash
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=ops:ros2_ws/src/robot_gateway \
  python3 -B -m unittest discover -s ops/tests
```

Exact proposed commands for **both** profiles, stop, rollback and evidence:
[G1/G4 runbook](staging-g1-g4-runbook.md). All activation and backend dispatch
remain subject to separate approval. Queue/CPU/PID limits do not prove a RAM
bound on a Pi without functioning memory cgroups.
