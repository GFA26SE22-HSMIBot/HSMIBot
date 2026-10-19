# SB-02B-PREP: isolated MINIMAL source preparation

Starting HEAD `6b29474`, 2026-10-20. **Offline source boundary implemented;
live MINIMAL remains NO-GO. Backend staging E2E remains separately NO-GO.**
No runtime was started, no package/overlay was built or installed, and no live
Docker/DDS/storage/Backend configuration was changed.

## Implemented Agent mechanism

Future explicit selection, **not executed or installed by this task**:
`ros2 run robot_agent robot_agent_wait_only_test_node` inside the approved ROS
container after Humble/approved overlay sourcing. Registration points to
`robot_agent.wait_only_test_node:main`. Normal
`robot_agent_node = robot_agent.agent_node:main` is unchanged and remains default.
There is no environment/profile auto-selection or host robot-up activation path.

[WaitOnlyTestAgentNode](../../../ros2_ws/src/robot_agent/robot_agent/wait_only_test_node.py)
uses the [same request/result pipeline](../../../ros2_ws/src/robot_agent/robot_agent/request_pipeline.py)
as normal RobotAgentNode: existing topics, StepRequest parsing, single worker,
workflow/step correlation, busy/duplicate checks, result serialization and cancel
matching. This is not a fake replacement Agent. Shared methods were moved from
agent_node.py; normal adapter/registry/TF setup and main remain in that module.
Normal admission hook is a no-op and its decoder remains ordinary json.loads.

The isolated entrypoint imports only rclpy/std_msgs and pure Agent pipeline,
registry, models and CONDITION modules. It does not import the normal agent_node,
Nav2/action/TF/ament, camera/cv_bridge/OpenCV, serial/I2C/audio/AI adapter modules
or World Model. It constructs no optional adapters, clients, TF listener/timer,
hardware controller or sensor/camera/voice producer. It creates only the existing
request/result and cancel request/result ROS interfaces and one worker executor.
Normal Agent retains all original adapter construction/dispatch rules.

[Strict admission](../../../ros2_ws/src/robot_agent/robot_agent/isolated_wait.py)
occurs before worker submission, COMMUNICATE preparation or any handler dispatch:

- Accept only parsed type CONDITION, action WAIT. Frozen StepRequest trimming
  is preserved; other case variants and all other operations are rejected.
- duration_seconds must be an actual integer exactly 1. This is the only positive
  integer <= 1 in the existing WAIT contract. Missing/null/bool/float/string,
  non-finite, zero/negative and oversized values fail; none is clamped.
- Optional reason retains existing CONDITION reasons/default DELAY; unknown
  reasons and extra params fail. Top-level keys are limited to workflow_id,
  step_id, type, action, params. No motion/media/voice/sensing combination passes.
- JSON is limited to 32 KiB, rejects duplicate keys/non-finite JSON constants,
  malformed/over-deep input. No expressions, code or arbitrary command config.
- A guarded CONDITION subclass rechecks admission even if dispatch is called
  directly, then delegates to the actual ConditionStep.execute/WAIT handler.
  Success is emitted only after that handler completes. Handler exceptions are
  returned as FAILED by the existing dispatcher; no synthetic success receipt.

For a valid request with rejected action/params/extra fields, FAILED retains
workflow/step IDs. Malformed envelope/JSON follows existing error semantics:
FAILED with null workflow/step, rather than inventing ambiguous correlation.
Default workflow and optional reason behavior remain compatible. WAIT cancellation
remains explicitly unsupported; mismatched targets fail, a cancellation result
does not terminate the step, and the accepted one-second WAIT may finish normally.
No shutdown hard-time guarantee or restart-safe dedup is added.

The passive process matcher recognizes the exact installed test-console suffix
as an Agent candidate, so normal+test duplicates are not silently missed. This
does not attest source/profile identity, enrollment, singleton across DDS peers,
process ownership or live readiness. 03A still blocks unreviewed extra containers.

## Staging Gateway: concrete proposal only, no runnable bypass

Historical SB-02B section. [SB-02C](staging-gateway-mock-backend.md) now implements
the separate staging source/recipe and one-WAIT mock; artifact deployment and
live activation remain unapproved/unverified. Production guards remain unchanged.

The production [launcher](../../../ops/container/gateway-entrypoint.sh),
[Dockerfile](../../../docker/robot-gateway.Dockerfile), gateway.yaml and all five
production defaults remain unchanged. Existing --run still requires all flags
false and empty Backend URL/token/CA fields, then seals that config. It cannot be
used for staging WSS by overriding a config/env/ROS argument.

Smallest proposed deployment change, requiring separate implementation review:

1. Add a distinct staging-only launcher in a **separately reviewed ARM64 staging
   image**, retaining the production launcher and its default ENTRYPOINT/CMD.
   No image, filename or executable staging mode is created by SB-02B-PREP.
2. Explicit staging entrypoint selection must occur in a reviewed deployment
   manifest, not an inherited environment switch or automatic fallback. Bind
   staging authorization, immutable source/image/container IDs, test-only Agent
   identity and explicit endpoint/credential references before startup.
3. Reuse the existing runtime/dependency check, closed mapping parser, Config
   business validation, canonical mount/UID/filesystem checks and sealed config.
   Add an independent strict staging validator; do not weaken validate_config or
   call direct Python to bypass it. Stage policy requires operator-supplied
   realtime/commands true and upload/map/catalog false. No flag is set by this task.
4. Keep existing WSS certificate/hostname checks, bearer header/private token
   reader, pinned transport, identity/session/expiry/deadline checks, durable
   command journal, final publication gate and request/result correlation intact.
   Backend admits only the one approved WAIT test. The isolated Agent enforces
   execution rejection independently of Backend policy; no wire-contract change.
5. Review/build/deliver/enroll the resulting new immutable artifact separately.
   Do not alter/tag the imported production image, bypass build guards, or infer
   source association from tag presence. No install/build/import/pull here.

Exact future operator inputs (in an untracked private deployment configuration):

| Field | Required staging choice / invariant |
|---|---|
| robot_id | hsmibot, matching the authorized staging token/session; no silent journal identity change. |
| upload_enabled / map_telemetry_enabled / catalog_sync_enabled | Explicit false. |
| realtime_enabled / commands_enabled | Explicit true only in a separately approved staging launch after isolation/enrollment. Never edit tracked defaults to arm them. |
| realtime_url | Operator-approved staging WSS endpoint; none selected or hardcoded here. No credentials/query/redirect workaround. |
| realtime_token_file | Absolute private same-UID regular single-link no-symlink file, mounted RO; scope, issuer, expiry, rotation/revocation approved out of band. No secret contents in source/log/evidence. |
| realtime_ca_file | Explicit approved CA path or empty for approved system trust. No TLS verification bypass. |
| upload_url / token_file / ca_file | Empty while Media upload is disabled. |
| state_dir | Approved dedicated persistent trial state, proposed container path /home/ubuntu/share/robot_gateway/state. No reuse/replacement of production journals without separate migration/backup review. |
| media_root / producer_media_root | Approved disjoint media mount/view, proposed /home/ubuntu/ros2_ws/media for both. No capture required for WAIT; Gateway media view RO. |
| map_id / map_catalog_file | Empty with map features disabled. |
| Timing/bounds | Existing TTL/skew/heartbeat/ACK/queue limits remain validated; operator reviews clock synchronization, durable cursor/ACK and single-session fencing. No proof of execution from ONLINE/ACK alone. |

Even disabled Gateway construction initializes queue.sqlite3/WAL/schema before
worker.lock/recovery. Staging realtime additionally opens realtime.sqlite3/WAL,
locks and recovers interrupted commands as NOT_PUBLISHED/DELIVERY_UNCERTAIN;
it does not replay physical commands. Map DB stays unused with map flags false.
New-schema initialization and existing-schema migration/recovery are stateful
operations requiring explicit approval, persistent mount/UID/mode checks,
consistent backup and compatible restore plans. Preserve trial state after
failure; do not erase/replace it to clear uncertainty or assume rollback undoes
DB writes. A new trial stream is not production recovery.

## Concrete offline deployment evidence checks

[minimal_preflight.assess](../../../ops/robot_ops/minimal_preflight.py) accepts a
caller-supplied dictionary only, opens nothing and invokes no command. It rejects
unknown/missing schema fields and checks the following consistency rules. Its
public FIELDS mapping is the exact evidence schema; no CLI activation or file
loader is added. Values in tests are synthetic, not deployment selections.

| Evidence group | Required evidence and offline check |
|---|---|
| age_seconds | Claimed snapshot age 0..30, real numeric/non-bool. This is a consistency field, not an authenticated clock/collector. |
| ownership | boot/run IDs, full ROS container ID, creator-owned PID/start ticks, exactly one Agent/Gateway after startup, and exact isolated entrypoint. Before start counts must separately be zero/no conflicts; the validator's one-instance assertion is for the proposed post-start evidence record. |
| gateway | Observed full container/image IDs equal separately approved IDs, Linux/ARM64, restart policy no. Manifest/config/source mapping and trusted enrollment still need actual review. |
| legacy | Exact observed/reviewed ID for hsmibot-ros, exited and explicit exclusion review. No adoption/removal/policy mutation; any changed/active legacy remains blocked. |
| dds | Agent/Gateway domain and rmw_ identifiers agree, peer manifest hash and isolation review supplied. Actual supported domain range, middleware interfaces/network/SHM/IPC behavior and authenticated participant exclusion still require live evidence. No domain/RMW selected by this task. |
| storage | Canonical disjoint absolute state/media paths, UID 1000, state mode 0700, supported ext4/xfs/btrfs, state RW/media RO, explicit init/migration and backup/restore review. Offline paths cannot prove actual mounts/permissions. |
| resources | Positive supplied available memory, finite CPU budget, positive PID budget, and either claimed memory enforcement or explicit uncapped-trial review. This validates data, not resource feasibility. Pi memory-cgroup limitation remains unresolved; no hard RAM cap is claimed. |
| cleanup | Positive startup <=120 s and stop <=60 s budgets, creator-cleanup review, automatic restart false. These are policy bounds, not demonstrated stop deadlines or a signal executor. |
| backend | Separate staging authorization, staging artifact, endpoint/TLS/scope and durable ACK/resume review. No endpoint, token or live probe is accepted as an activation instruction. |

Each group reports offline_check PASS/BLOCKED. Even an entirely consistent record
has overall_status UNVERIFIED, command_ready=false, control_authorized=false,
actions=[]. Caller assertions do not attest reality or grant approval. Existing
bounded inspection/supervision supplies selected facts only; collection of new
Gateway/DDS/storage/owner evidence and narrow exact-ID legacy exclusions needs
separate review. Do not suppress unknown containers or use Store/queue CLI as a
passive DB probe.

## Remaining NO-GO and exact next steps

1. Review/package/install the isolated entrypoint in an approved overlay under a
   separate task; prove the installed dependency/source identity and no optional
   adapter imports. Never run the standard Agent alongside it as a substitute.
2. Implement/review the staging launcher/image proposal separately, then obtain
   artifact delivery and runtime enrollment approval. Production guard stays intact.
3. Establish actual DDS/domain/RMW/interfaces/peers, legacy exclusion, persistent
   trial mounts/permissions/backup/init policy and measured Pi resource headroom.
4. Implement/review creator-owned lifecycle and bounded observation/cleanup;
   robot-up/down remain pure plans/stubs. Do not kill Docker exec CLI and claim
   its child stopped, signal discovered PIDs, delete journals or auto-restart.
5. Obtain operator approval for exact container/process identities, isolated
   participant set, database initialization/migrations, resource risk/budgets and
   startup/stop/rollback scope. Then separately authorize first local runtime smoke.
6. Backend E2E requires a separate checkpoint: staging endpoint/auth/TLS/token,
   durable ACK/resume/idempotency, clocks and exactly one correlated WAIT. This
   neither requires nor establishes FULL motion-authority approval or production E2E.

The [SB-02A checkpoint/timeouts sequence](minimal-bringup-go-no-go.md) remains a
review plan, not an executable procedure. Installed runtime, DDS, resource/storage
and cleanup evidence remain UNVERIFIED despite source/mocked tests passing.
No backend contact, ROS/Gateway/Agent live execution, hardware/DB operation or
Docker lifecycle command occurred in this task.

Verification on 2026-10-20: **289 stdlib unittest methods passed, 0 failures,
0 errors, 0 skips** (all original 266 plus 23 new; 2.496 s). Tests import actual
Agent modules only with fake ROS and a manual executor; WAIT sleep and normal
hardware adapters are faked. They exercise actual shared parsing/dispatch/result
code, every Gateway allowlisted non-WAIT operation, bounds, correlation, busy/
duplicate/cancel/error handling, and evidence consistency without runtime I/O.
Normal constructor expanded with the shared initializer, close, zone callback
and five moved pipeline methods are AST-identical to baseline; normal main is
unchanged. Gateway production artifacts/config and frozen models/ConditionStep
are byte-unchanged. Python 3.10 grammar, shell syntax and document/whitespace
checks passed; actual installed Python 3.10/ROS execution remains unverified.

NO_RUNTIME_ACTIVATION / NO_CONTAINER_MUTATION / NO_HARDWARE_ACTIVATION /
NO_BACKEND_E2E.
