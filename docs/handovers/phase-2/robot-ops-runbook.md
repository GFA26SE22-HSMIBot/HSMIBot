# ROBO-OPS-01: passive operations inspection

For the additive SB-01 FULL/MINIMAL dependency plans and safe wrappers, see the
[Simple Bringup runbook](simple-bringup-runbook.md). Its up/down interfaces are
offline stubs; active lifecycle remains unavailable. The historical evidence
and passive inspection contracts below remain unchanged.

Baseline: `cbe0524` on `feat/robot-ops-bringup`. This patch implements an
observation-only CLI. It does not implement startup, shutdown, deployment,
remediation, device testing or Backend verification. Agent/Gateway source,
contracts, configuration and existing launch behavior remain unchanged.

## Usage

From the repository root, using Linux Python 3.10 or later:

```bash
python3 scripts/robot-ops --help
python3 scripts/robot-ops doctor
python3 scripts/robot-ops status --json
python3 scripts/robot-ops plan --json
python3 scripts/robot-ops doctor --profile gateway-observation --json
python3 scripts/robot-ops status --profile stationary-observation
```

Each subcommand supports `--help`, `--profile NAME` and `--json`. Options follow
the subcommand. No dependencies need installation for this CLI. The wrapper
disables Python bytecode writes before importing the operations package.

- `doctor` includes named prerequisite checks in human-readable output.
- `status` gives a compact capability summary.
- `plan` makes the same passive observations and lists review gates. It neither
  emits executable startup commands nor executes plan actions.
- All three JSON outputs contain the full evidence report. Observations occur
  independently for each invocation; this tool does not persist a cache or log.

Do not automatically remediate a nonzero exit, restart the container, or enable
features based on this report. Run these commands manually; no service, scheduler
or auto-start configuration is installed by this patch.

## Profiles

`ops/config/profiles.json` contains a closed, versioned configuration. Every
capability appears exactly once under `required`, `optional` or `disabled` in each
profile. Unknown capabilities, duplicate JSON keys, duplicate/missing capability
entries and additional fields are rejected before invoking Docker. Profiles
cannot contain executable commands, device paths or credential configuration.

| Profile | Required observations | Optional observations |
|---|---|---|
| `observation` (default) | Shipped Gateway flags | Container, Agent, Gateway, camera, vision, motion, environment, audio and separate freshness/readiness evidence |
| `gateway-observation` | Container, shipped Gateway flags, Gateway prerequisites/process | Data freshness and authenticated Backend readiness |
| `stationary-observation` | Container, shipped Gateway flags, Agent and camera prerequisites/processes | Gateway, vision, motion, environment, audio and separate freshness/readiness evidence |

Navigation, motor control, legacy broad bringup and automatic startup are always
`DISABLED`. In the Gateway-only profile, Agent/camera/sensing/vision/audio
capabilities are also disabled. Profiles only select observations: a required
camera does not authorize starting or opening the camera.

## Status and exit-code contract

A capability aggregates its named checks. Status precedence within a capability
is `BLOCKED`, `DEGRADED`, `UNVERIFIED`, `PASS`, then `DISABLED`.

| Status | Meaning |
|---|---|
| `PASS` | The specifically named observation passed, such as a regular source file existing, the container reporting running, or one matching process being observed. This is not physical readiness. |
| `DEGRADED` | A complete process snapshot had no matching process, a matching process was stopped/zombie/dead, or observation evidence was stale. Absence in a snapshot is not proof of a deliberate shutdown. |
| `BLOCKED` | An observed prerequisite failed: missing Docker/container/file/device, stopped container, wrong metadata type, duplicate matching processes, or a shipped feature flag enabled. |
| `UNVERIFIED` | Permission restrictions, timeout, unsupported/malformed evidence, incomplete process scan, unknown evidence age, or a fact that passive inspection cannot establish. |
| `DISABLED` | Excluded by the profile. No activation action is available. |

For overall aggregation, an optional capability's `BLOCKED` becomes `DEGRADED`;
it does not make an unrelated required capability blocked. The same precedence
then applies. Optional `UNVERIFIED` still prevents an overall `PASS`. Required
runtime capabilities normally remain at least `UNVERIFIED` because their
container imports, data and execution readiness are deliberately not tested.

| Exit | Meaning |
|---:|---|
| 0 | Overall `PASS`/all checks disabled, or `--help`. Never means the robot or Backend is ready. |
| 1 | Overall `DEGRADED`. |
| 2 | Overall `BLOCKED`. |
| 3 | Overall `UNVERIFIED`. |
| 64 | Invalid arguments, unknown profile or missing/unreadable/malformed profile configuration; no Docker inspection occurs for invalid profiles. |
| 70 | Unexpected internal inspection failure; private exception text is suppressed. |

For exits 1/2/3, stderr provides the overall status and states that no remediation
was attempted. Exits 64/70 provide a controlled error code. JSON stays on stdout.
Error reports retain the top-level JSON shape, use `profile: null`, empty
capabilities/evidence/plan and a controlled warning. Invocation/profile failures
use `overall_status: BLOCKED`; `exit_code` distinguishes them from failed checks.
Ordinary `--help` prints argparse help and exits without inspection.

## JSON evidence

Schema version `1.0` has these stable top-level fields:

| Field | Type / meaning |
|---|---|
| `schema_version` | String, currently `1.0` |
| `observed_at_utc` | UTC report-assembly time, ISO 8601 with `Z` |
| `profile` | Selected profile name, or null on controlled errors |
| `command` | `doctor`, `status` or `plan` |
| `overall_status` | Status enum above |
| `capabilities` | Array: `name`, `requirement`, `status`, `check_ids` |
| `evidence` | Array: `check_id`, `capability`, `status`, `observed`, `observed_at_utc`, `evidence_age_seconds` |
| `warnings` | Controlled code strings; no raw subprocess/exception text |
| `plan` | Review steps for `plan`, otherwise empty; every step has `starts_processes: false` |
| `exit_code` | Integer matching the process exit status |

This JSON example is an **excerpt** of a synthetic report, not a real robot
measurement. A successful full report includes all 16 capability entries and
their selected checks:

```json
{
  "schema_version": "1.0",
  "observed_at_utc": "2026-10-17T00:00:00.000Z",
  "profile": "gateway-observation",
  "command": "status",
  "overall_status": "UNVERIFIED",
  "capabilities": [
    {
      "name": "backend_readiness",
      "requirement": "optional",
      "status": "UNVERIFIED",
      "check_ids": ["backend_readiness.readiness"]
    }
  ],
  "evidence": [
    {
      "check_id": "backend_readiness.readiness",
      "capability": "backend_readiness",
      "status": "UNVERIFIED",
      "observed": {"code": "NO_AUTHENTICATED_E2E_EVIDENCE"},
      "observed_at_utc": "2026-10-17T00:00:00.000Z",
      "evidence_age_seconds": null
    }
  ],
  "warnings": ["PASS_APPLIES_ONLY_TO_NAMED_CHECK", "BACKEND_AUTHENTICATED_E2E_UNVERIFIED"],
  "plan": [],
  "exit_code": 3
}
```

Evidence time is the time the tool records an observation, not a timestamp from a
camera, sensor, Agent or Backend. For successful Docker snapshots, observation age
comes from the collector's monotonic clock; over 30 seconds is stale. Unknown or
invalid ages are null. File/device metadata and data/Agent/Backend readiness have
null evidence age: file existence never supplies a data timestamp. No process
uptime or sensor freshness is inferred from filesystem modification times.

## Passive boundary and limits

The only subprocess argument vectors are fixed in `inspection.py`:

```text
docker --host unix:///var/run/docker.sock inspect --format <fixed selected-field JSON template> gfa26se22-hsmibot-ros
docker --host unix:///var/run/docker.sock top gfa26se22-hsmibot-ros -eo pid,comm
```

The inspect template selects only container ID/name/state/running. It does not
request environment variables, full configuration, logs or errors. Docker uses a
minimal environment, fixed PATH and `/nonexistent` HOME; inherited Docker
contexts, remote-host settings, auth configuration and credential environment
values are not forwarded. A trusted installed Docker CLI and local daemon are
prerequisites. Missing Docker, daemon failure and permission restrictions produce
controlled evidence; the tool never invokes sudo or requests escalation itself.

Each query has at most a 3-second execution timeout and a 64 KiB combined output
capture limit. Failed stderr is classified into fixed codes and discarded. An
over-limit/timed-out query kills only its own Docker CLI child, with a bounded
0.25-second reap wait; it sends no container stop command. Collection has an
8-second scheduling budget, at most 128 process candidates, and bounded file
reads (32 KiB profiles, 64 KiB Gateway YAML, 16 KiB cmdline, 4 KiB process stat).
These are application limits, not hard realtime guarantees against a stalled
kernel filesystem operation or process creation. Time-budget exhaustion becomes
`UNVERIFIED`; no further subprocess work is scheduled.

Selector/read failures produce controlled I/O errors. A kill/reap/stream-close
failure produces a controlled cleanup error, still attempts the bounded reap and
closes both pipe streams independently. If the OS refuses to kill/reap the owned
probe, cleanup is not claimed successful. No arbitrary exception text is printed.

The top query retains `PID COMMAND` titles: Linux Docker/Moby needs the PID title
to filter its ps output. The CLI explicitly validates and skips exactly this
two-column header. Missing/duplicate/unknown headers, empty/header-only output,
malformed/duplicate PIDs, extra columns and over-limit rows are `UNVERIFIED`.
Padding spaces/tabs are accepted. PIDs are visited in numeric order and matching
process arrays are sorted by numeric PID/start ticks, independent of Docker order.

The tool reads command lines and stat metadata only for PIDs returned by the
selected local container's Docker process query. Exact executable/script argument
positions distinguish known package console scripts and audited absolute vision
script paths. Shell/`ros2 run` parents, arbitrary argument occurrences, abbreviated
process names and Python `-c`/`-m` are not accepted as exact identities. PID start
ticks are checked before/after cmdline reading; stopped/dead states are recorded.
Raw argv, process names, arbitrary paths and credentials are never serialized.
The complete container process snapshot may be examined to identify selected
roles even when other capability reports are disabled.

An inaccessible/malformed/oversized process snapshot cannot prove uniqueness or
absence. It remains `UNVERIFIED` unless multiple exact matches already establish
ambiguity. Unusual invocation forms can be missed and reported as no exact match.
This is argv-based observation, not binary attestation, ownership, a lifecycle
lock or authorization to signal a PID. Races after observation remain possible.

Source/package/model/interpreter and device checks use metadata only. `/dev`
entries are never opened. A device alias may be followed by stat to check its
target type, without changing it or proving permission to use it. The only
non-proc files whose content is read are the profiles and shipped Gateway YAML.
Content inspection first pins the path with Linux `O_PATH | O_NOFOLLOW`, which
does not activate device/FIFO open callbacks. fstat rejects symlinks, directories,
devices, FIFOs, sockets and other non-regular types before any readable open.
Only a verified regular inode is reopened through `/proc/self/fd/<owned-pin>`;
device/inode identity and type are checked again, and bounded reads follow.
Replacing the original pathname cannot redirect this reopen. Both owned
descriptors are closed on success/error. Missing O_PATH/procfs or a failed reopen
fails closed with no direct-path fallback. File access uncertainty is reported
as `UNVERIFIED`, or a controlled `BLOCKED` profile-configuration error.
Trusted repository ancestry and genuine local Linux procfs remain assumptions;
this does not promise an immutable snapshot of concurrently edited file contents.

Gateway parsing uses a complete, fail-closed parser for a narrowly defined flat
YAML subset matching the actual shipped `gateway.yaml`. It does not extract
flag-looking physical lines from arbitrary YAML. No PyYAML dependency is added:
although the Gateway uses that library inside ROS, its availability cannot be
assumed for this host-side stdlib CLI.

Every entry must satisfy the supported grammar and its field type before any
flag result is reported:

- ASCII text, LF or CRLF line endings, and spaces only. Tabs, standalone CR,
  vertical tabs, form feeds, other controls, DEL, BOM and non-ASCII separators
  are unsupported even in comments. Space-only blank lines and full-line
  comments are allowed.
- One column-zero known lowercase configuration key, `:`, at least one space,
  and one complete single-line scalar token. Duplicate/unknown keys, indentation,
  nesting, sequences, documents/directives and mapping merge syntax are rejected.
- Optional trailing spaces and a comment beginning with `#` separated from the
  scalar by spaces. `false#text` is not a boolean/comment pair.
- Booleans are actual typed `true`/`false` values. Integers are canonical unsigned
  decimal tokens (0 or a nonzero digit followed by digits), at most 20 digits.
  Numeric fields additionally accept fixed decimal notation, at most 32
  characters; exponents, signs, octal/hex, infinity and NaN are unsupported.
- Plain text starts with an ASCII letter, underscore or slash, then uses only
  letters/digits and `_./:@+%=-`; a final colon or implicit null/boolean-like
  reserved word is rejected. Single/double-quoted text may use the same token
  characters or be empty. Embedded whitespace, escapes and embedded quotes are
  unsupported. Quoted text remains a string, including `"false"`.
- A closed registry validates each known field as text, integer, number or
  boolean, matching the frozen Gateway Config annotations. All five flags must
  exist exactly once at the root and have boolean types. Other known fields may
  be omitted; Gateway runtime defaults/business validation are not reproduced.

Thus multiline quoted strings and block scalars cannot hide or supply flags:
their opening entry fails the grammar immediately. Anchors, aliases, tags,
collections and other unsupported syntax are `UNVERIFIED`; there is no alternate
parser or permissive fallback. A true flag is `BLOCKED`; only five boolean false
values after complete mapping validation can pass the named defaults check.
Missing, string-valued or ambiguous flags never produce disabled flag values.

The registry deliberately fails closed on future configuration fields until
reviewed. This validates representation and field types, not all Gateway business
limits, credential validity, private deployment overrides or physical readiness.
Only the five booleans are reported; other values, URLs and credential paths are
not printed. This verifies the **shipped source defaults**, not installed copies
or the running Gateway configuration. The actual config/flags are unchanged.

## What remains unverified

Keep these independent, even when a process check passes:

- **Process existence:** a matching PID was observed. It may be unhealthy, idle,
  blocked or about to exit. A live worker is not proof that work succeeds.
- **Data freshness:** no ROS subscriber, topic query, image capture, serial/I2C
  read or database/log query is made. Camera, detection, zone and localization
  freshness remain `UNVERIFIED`.
- **Local Agent readiness:** no acceptance/idle API exists in the frozen contract.
  A listening process does not establish that an action can run safely.
- **Authenticated Backend readiness:** no network request or credentials are
  used. It is always `UNVERIFIED` when selected. A process, socket, WSS session,
  configuration file or historical mock PASS never supplies authenticated E2E.
- **Container dependencies:** listed prerequisites come from audited source.
  Container imports, installed overlays, SDK/model hashes, AI wheels, gallery,
  device permissions and actual playback are not tested.

Examples: `/dev/arduino` can pass a metadata check while telemetry is unverified;
one Agent process can pass identity while idle state is unverified; the five
source flags can pass while effective runtime flags remain unverified. MJPEG
`/health` is deliberately not requested and would not prove fresh frames.

## Hardware and compatibility restrictions

Do not reuse `start_hsmibot.sh`, legacy bringup/startup_check, controller/odometry,
joystick, init-pose, Nav2 or SLAM launches as health probes. Some open hardware or
publish actuator commands. No launch, `ros2` command, Docker start/stop/exec,
serial/I2C open, physical step dispatch, Backend probe, Gateway queue CLI,
database migration or automatic remediation is provided here.

Exactly one robot is assumed. No Agent/Gateway imports or contracts are changed.
No camera adapter, media server, Step Type, ROS topic, map/zone/boundary,
navigation policy or production feature flag is changed. Existing manually
started processes are never adopted or signaled. The unrelated `tructure"`
file is outside this patch and must be preserved.

## Offline verification and rollback

Run the focused standard-library suite only:

```bash
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=ops python3 -m unittest discover -s ops/tests -p 'test_*.py' -v
git diff --check
```

Tests inject container/process/device evidence and create isolated temporary
fixtures. They never query real Docker/ROS, open real devices or read runtime
journals. Tests of the subprocess boundary replace Popen with local pipe fakes;
they launch no child processes. Coverage includes missing/inaccessible resources,
exact/stopped/duplicate processes, stale/unknown evidence, profile validation,
timeouts/output bounds, redaction, JSON fields and forbidden commands. A write
guard rejects writable os.open, builtins/io.open (including pathlib), and relevant
filesystem mutation calls during fixture inspection, then verifies fixture contents
are unchanged. Guard self-tests demonstrate that prohibited calls are intercepted.
Temporary FIFO fixtures exercise path-only rejection and pathname replacement;
device/block/socket types are simulated, without creating/opening actual devices.

Safe syntax checking uses `ast.parse` rather than bytecode compilation. Help can
be inspected without collecting runtime evidence. New test results are offline
unit evidence only; no hardware E2E or production Backend PASS is claimed.

Initial ROBO-OPS-01 workspace verification on 2026-10-17: **48 unittest methods
passed, 0 failures, 0 errors, 0 skips** (0.234 seconds). Independent final review
subsequently required the targeted corrections below; that earlier count did not
establish the real Docker top contract or the additional safety cases.

### ROBO-OPS-01-FIX-01 evidence

On 2026-10-17 the exact focused command above passed **78 methods: original 48
retained plus 30 new regressions; 0 failures, 0 errors, 0 skips**, in 0.922 seconds.

| Correction | Offline evidence |
|---|---|
| Docker top contract | Header-bearing fixed query; padded/compact PID COMMAND fixtures; missing/ambiguous headers, invalid/duplicate PID, empty output, exact process limit and Docker errors |
| Security-critical flags | true/false, separated comments, unseparated hashes, quotes, alternate/malformed scalars, missing/duplicate keys; uncertain input never produces disabled flags |
| Pinned regular-file reads | Regular/symlink/directory/FIFO and simulated device/block/socket types; pathname replaced by temporary FIFO still reads original inode; reopen/fstat/read failures close descriptors; no unsafe fallback |
| Deterministic process JSON | Numeric PID/start-tick order; identical frozen-clock reports across reversed Docker enumeration for doctor/status/plan |
| Subprocess cleanup | Selector construction/register/select, read, kill/exit race, wait and stream-close errors; combined stdout/stderr cap boundary |
| Inspection/schema guards | pathlib/io.open/mutation guard self-tests; nested JSON types/enums, unique checks/references, profile roles and error/privacy assertions |

All five Python entrypoint/module/test files passed static Python 3.10 grammar
parsing; profiles JSON parsed. Inspected APIs support Python 3.10 on Linux. Tests
ran with host Python 3.13.5; actual Python 3.10 execution remains unverified.
Ordinary Git whitespace checks and individual untracked-file checks against
`/dev/null` are required because ordinary `git diff` excludes new files.
Only inspection.py, test_inspection.py and this runbook are changed by FIX-01;
the original wrapper, package initializer, CLI renderer and profiles are preserved.
No live Docker query or doctor/status/plan invocation against the robot was run.
CLI JSON validation uses injected observations, never real Docker/ROS/hardware.

### ROBO-OPS-01-FIX-02 evidence

Review-02 found that validating extracted scalar values still allowed physical
lines to masquerade as YAML mapping entries: missing colon separation, non-YAML
line separators, and flags inside multiline quoted text could pass. FIX-02
replaces that extraction with the closed typed mapping parser described above.

On 2026-10-17 the focused command passed **94 methods: all 78 retained plus 16
new regressions; 0 failures, 0 errors, 0 skips**, in 1.009 seconds. The old tab
test inputs remain, with stronger UNVERIFIED assertions: the actual Gateway YAML
loader rejects those inputs, so preserving their previous PASS expectation would
preserve a defect. No prior test method was deleted. An initial new standalone-CR
fixture inadvertently constructed supported CRLF; it was corrected to exercise
standalone CR before the passing run.

New evidence covers the exact shipped configuration, LF/CRLF, known-field types,
closed-registry agreement with the frozen Config annotations, missing mapping
separation, every reviewed control separator, multiline quotes, block scalars,
duplicates, indentation/nesting, sequences, aliases/tags/anchors/flow collections,
documents/directives, unknown fields, malformed nonflag values, missing/quoted
flags and typed strings/numbers. JSON/error redaction and existing output schema,
capability names and exit codes are preserved. Test fixtures and source inspection
only: no live Docker, ROS, runtime or hardware query is involved.

The resolved Docker top query/parser, pinned-file reader/subprocess boundary and
numeric process ordering are not rewritten by FIX-02. Protected source fragments,
the four excluded operations files, actual Gateway YAML and unrelated `tructure"`
are checked for unchanged hashes. Python 3.10 grammar/API review remains static;
the unit execution interpreter is Python 3.13.5. The CLI still needs a separately
approved passive runtime check and independently reviewed release decision.

Rollback consists of ceasing use of this CLI and removing/reverting only its
seven approved additive files during a separately authorized change. No service,
container, device alias, database, active map or runtime configuration needs
rollback. Do not use Git clean or delete the unrelated untracked file.

## ROBO-OPS-02: opt-in Gateway image and launcher

This patch provides deployment artifacts and offline tests, not deployment
approval. It does not build an image, replace the running container, install host
packages, start Gateway, touch existing journals, or enable any feature flag.
The observation CLI and its ROBO-OPS-01 behavior are unchanged.

### Inspected runtime and base image

On 2026-10-17, branch `feat/robot-ops-bringup`, starting HEAD
`f64550ee617e9ddcb59aa38789919c3f0dd37ab9`, selected read-only Docker metadata
confirmed Linux/ARM64 and this local immutable base reference:

```text
gfa26se22-hsmibot-humble@sha256:1f21a927b827d0604fe841416ffce3b4c53f05ff858cd68a13fd6ea3c2190eae
```

Docker resolved both the existing `aurora930` tag and this digest to image ID
`sha256:1f21a927b827d0604fe841416ffce3b4c53f05ff858cd68a13fd6ea3c2190eae`.
This is local daemon evidence, not a registry pullability/signature attestation.
The digest was observed, not invented. No image pull or container exec was used.

The running container's configured user is `ubuntu`, with no configured
entrypoint. Selected mount metadata confirmed workspace binds at
`/home/ubuntu/ros2_ws` and `/home/ubuntu/deptrum_ws`, and the share bind at
`/home/ubuntu/share`. The existing default media directory is inside the workspace
bind. Those observations describe the existing container; a future derivative
container must explicitly provision its own approved persistent mounts.

The original `docker/Dockerfile` provisions Ubuntu 22.04, ROS Humble, system
Python/pip/venv, colcon, and UID/GID 1000 `ubuntu`. Its apt sources and Ubuntu tag
are mutable; this patch derives from the verified image digest rather than
rebuilding that original recipe. The historical runtime inspection in
[architecture.md](architecture.md) established container Python 3.10.12 and ROS
imports after Humble sourcing. No new in-container interpreter/import probe was
run: the task forbids Docker exec.

The inspected installed Gateway console script starts with
`#!/usr/bin/python3`; its editable egg-link points into the old workspace build.
Activating a venv cannot change that shebang. The new image instead builds a
separate, non-symlink colcon overlay under `/opt/robot-gateway/install`, preserving
the real console-script suffix. The launcher explicitly invokes
`/opt/robot-gateway/venv/bin/python <installed-console-script> --config ...`.
It sources Humble and the private overlay, clears inherited Python overrides,
and disables user site packages and bytecode writes. Existing process identity
matching already recognizes this interpreter/script form.

### Image contract and dependency closure

**FIX-01 blocks every build request.** `ops/container/gateway-build.sh` must run
before any future build is considered. Its default/help path performs no Docker
queries and no mutations. `--preflight` and explicit `--build` validate arguments
before issuing only selected read-only local image, builder and daemon-store
queries. Neither mode currently invokes a build or reports successful preflight.
Do not bypass it with a direct Docker build: Docker evaluates `FROM` before any
`RUN` check. Dockerfile comments/guards cannot intercept a manual bypass.

The preflight requires both independently approved values: the exact reference
above and the exact expected image ID above, plus an explicit builder name.
It checks image ID, Linux/ARM64 and actual RepoDigests membership. It pins the
Docker endpoint to the local Unix socket, ignores inherited Docker configuration,
and uses isolated system Python. It never derives a repository digest from an
image configuration ID. A daemon-reported association is local evidence, not
upstream manifest provenance or a signature attestation.

Builder inspection uses documented `buildx inspect NAME` without `--bootstrap`;
ROBO-OPS-02D-FIX-01 accepts the installed Buildx 0.37.1 text layout, including
indented Features, Labels and numbered GC Policy sections. Additional scalar
metadata is informational. Identity fields come only from the unindented builder
header and single node; duplicate/conflicting fields, misplaced identity fields,
multiple nodes, unknown sections and malformed output reject. `BuildKit` and
`BuildKit version` are one logical field, so supplying both rejects.
The only supported selection is builder/node `default`, driver `docker`, endpoint
`default`, status `running`, and exactly `linux/arm64`. The Docker command's fixed
`--host unix:///var/run/docker.sock` and empty client configuration bind this
default endpoint to the local daemon; inherited contexts are not trusted.
Buildx initializes client metadata even for inspect. It gets a private 0700
temporary Docker configuration under `/tmp`, removed after the query, including
on failure. User credentials/configuration are never copied or modified. Image
and daemon queries retain `DOCKER_CONFIG=/nonexistent`; no persistent client or
daemon/builder configuration is changed.
Daemon-store inspection selects OS, architecture, storage driver and DriverStatus
only. Missing metadata, missing/invalid builders, unexpected endpoints/platforms,
multiple/stopped nodes, non-docker drivers and unknown stores reject. Even valid
local default-builder metadata with recognizable store metadata returns exit 2:
`GATEWAY_BUILD_BLOCKED; BUILDER_LOCAL_ONLY_UNPROVEN; NOT_BUILT`.
These observations cannot prove the builder resolves the approved reference
exclusively from its own image store. No builder/store combination is approved
for builds by this patch. `--pull=false` and `--network=none` alone are not proof
of offline base-image resolution; the latter controls build-step networking,
not a guarantee covering the resolver. Package installation also needs a
separately reviewed artifact supply if a fully offline build is later required.

The following is the inspection-only interface, not a build authorization; it
has been exercised against the local default builder in ROBO-OPS-02D-FIX-01,
reaching the deliberate final block without invoking a build:

```bash
bash ops/container/gateway-build.sh --preflight \
  --base-image gfa26se22-hsmibot-humble@sha256:1f21a927b827d0604fe841416ffce3b4c53f05ff858cd68a13fd6ea3c2190eae \
  --approved-image-id sha256:1f21a927b827d0604fe841416ffce3b4c53f05ff858cd68a13fd6ea3c2190eae \
  --builder default
```

If RepoDigests is empty/missing, stop: no image-ID or mutable-tag fallback is
implemented. Recovery requires separately authorized restoration of the original
approved image-store metadata from a trusted backup, then reinspection of the
exact reference, configuration ID, actual repository digest association and
platform. If that association cannot be recovered, retain the image unused for
builds. Do not tag an image-ID hash as a repository digest or assume save/load
restores repository digest associations. An alternative needs an independently
reviewed immutable local input format supported by the selected builder, with
the real manifest digest checked against its referenced configuration and layers,
plus an enforced and tested prohibition on remote resolver access. That mechanism
is outside this patch and has not been established. Restoring daemon metadata
alone does not clear the builder-resolution block.

Resolver/networking distinctions and inspection options were checked against
Docker's [build reference](https://docs.docker.com/reference/cli/docker/buildx/build/)
and [builder inspection reference](https://docs.docker.com/reference/cli/docker/buildx/inspect/).

The Dockerfile retains an explicit `GATEWAY_BASE_IMAGE` argument with no default,
and its post-FROM defense-in-depth guard now accepts only the approved reference.
Future image checks require ARM64, Ubuntu 22.04, Python 3.10, and the Humble setup
file. Those checks have not run in an image. The build context remains the
repository root.

The venv uses `--system-site-packages` for ROS and distro PyYAML. Pip installs only
the existing seven exact requirements, with `--no-deps`, binary wheels only,
no cache/bytecode compilation, and `--ignore-installed` to materialize all seven
pins inside the venv without removing/upgrading system packages:

```text
websockets==16.1.1
jsonschema==4.25.1
attrs==26.1.0
jsonschema-specifications==2025.9.1
referencing==0.37.0
rpds-py==0.30.0
typing_extensions==4.16.0
```

No dependency or version is added to Gateway's declared closure. Colcon builds
only `robot_gateway` using build tools inherited from the immutable base. No apt
installation, system pip installation, or optional-extra dependency resolution is
performed. The image copies the reviewed YAML parser/bounded reader without
changing it. Builds use the source/configuration in the reviewed checkout.

The final build step, as `ubuntu`, performs import verification with the actual
venv interpreter after sourcing ROS. It checks all seven distribution versions
and imported module origins, rclpy/generated ROS messages, tf2, PyYAML, SQLite,
Gateway Media/M4/M5 modules, protocol schemas, console-script metadata and
shebang. Gateway modules must resolve inside the private install, not an old
workspace overlay. It never calls a node main, rclpy.init, Store constructor,
queue CLI, or network transport. Missing ARM64 wheels, incompatible imports,
or absent base packages fail the future build; they do not trigger an unpinned
fallback. This import gate is implemented but has **NOT_RUN** against an image.

Version/digest selection is explicit. The existing requirements have no wheel
hashes; the patch does not claim bit-for-bit image reproducibility or verify a
remote package index. Artifact provenance/hashes, registry availability and
image build/import results remain release-review inputs.

### Launcher and persistent storage contract

`ops/container/gateway-entrypoint.sh` defaults to help with `NOT_STARTED`.
The image's default command is `--help`. Its only supported forms are:

```text
--help
--verify-image
--verify --config ABS_PATH --state-mount ABS_PATH --media-mount ABS_PATH
--run --config ABS_PATH --state-mount ABS_PATH --media-mount ABS_PATH
```

Argument order is fixed. Extra/duplicate arguments, shell text and ROS argument
forwarding are rejected. `--verify-image` checks imports only. `--verify` adds
bounded config parsing, actual Config business validation and mount/directory
metadata validation. It creates no state, reads no media or journal content,
opens no devices, acquires no locks, and starts no ROS/network activity. It
reports Backend readiness as unverified. Verification does not prove successful
future writes, disk capacity, backup durability, exclusivity, or live readiness.

Deployment config must explicitly contain `state_dir`, `media_root` and
`producer_media_root`; no production paths are inferred. All five feature flags
must be actual false booleans. Upload/realtime endpoints, token paths and CA
paths must be empty for this release. The shipped YAML is unchanged. Canonical
existing absolute paths are required, without symlink aliases or traversal.
The closed ROBO-OPS-01 YAML subset intentionally applies here as well.

Operators must declare exact, existing persistent mountpoints with
`--state-mount` and `--media-mount`. Linux `/proc/self/mountinfo` must substantiate
those declarations. State/media must lie under their corresponding mounts and
must not overlap. Only ext4/xfs/btrfs backing filesystems are currently supported;
root fallback, overlay, tmpfs, unsupported filesystems, ambiguous mount targets,
and nested mounts hiding the declared storage are rejected. FIX-01 also rejects
every descendant mount under state/media, including mounts hiding database
files or media subdirectories. Mountinfo parsing checks record shape, IDs,
device identity, canonical backing roots/targets, escapes, propagation fields,
and unambiguous read/write options. Backing roots include the configured path's
suffix below its declared mount. Same-device identical/ancestor backing paths
reject; distinct sibling directories on the same filesystem remain supported.
Descriptor identities supply an independent inode/ancestor alias check and must
agree with the mount's device and pathname permissions. State must be on a
read/write mount, owned by UID 1000 with mode 0700. Media may be read-only, must
be owned by the runtime UID, and must not be group/world writable. Nothing is
created or chmod/chowned by verification. A persistent host bind/volume and its
backup/retention policy still require explicit operator provisioning and review;
mount metadata alone cannot establish storage lifetime across host loss.

Actual operational files under `state_dir` are `queue.sqlite3`,
`realtime.sqlite3`, `maps.sqlite3`, their SQLite WAL/SHM companions, `worker.lock`
and `realtime.lock`. Queue tables hold Media acceptance/delivery state; Realtime
holds inbox, execution tombstones, outbox, telemetry and identity metadata; Maps
holds map identity/cache and catalog proposal records. Preserve each database
with its companions and consistent backup policy. Optional `map_catalog_file`
is a separate operator-provided read-only catalog, disabled by the existing flags.
Media is stored under the configured producer/local roots, outside state storage.

Only explicit `--run` can execute Gateway. After the same verification it passes
a sealed, inherited Linux memfd containing the validated disabled configuration
to the inspected console script. An edit/replacement of the original YAML between
verification and node startup cannot enable a feature. No disk config copy is
created. FIX-01 pins every directory ancestor with O_PATH/O_DIRECTORY and
O_NOFOLLOW on component opens, compares a second independent directory walk,
rechecks held descriptors and rereads mountinfo before reporting verification
or preparing execution. Symlink substitutions, observed inode/permission changes,
unlinked directories and mount snapshot changes reject; descriptors close on
both success and error. It opens no Gateway database or media file.

Directory/mount ancestry must remain trusted and stable after validation and
through Gateway startup. These checks detect changes during validation; they
cannot make later path-based Gateway opens atomic with the check or prevent a
privileged actor changing the mount namespace afterward. Verification is a
point-in-time result, not a storage lease. No adversarial namespace isolation or
runtime race-proof guarantee is claimed. Live execution remains separately gated.

Running Gateway even with all features disabled still initializes/migrates the
Media database, locks/recoveries, starts its worker and subscribes to Agent
results. It is **not** a passive inspection action. This patch does not invoke
that path against real ROS/storage; its execution is mocked in offline tests.
Before any later run, independently approve state backup/migration compatibility,
process ownership/singleton policy, DDS/domain isolation, mounts/UID permissions,
and resource effects on the existing Agent/camera. Do not use the reconciliation
CLI as a read-only verifier: it also constructs database stores.

### Offline evidence and remaining gates

The required unittest discovery command passes **126 methods: 94 existing
ROBO-OPS-01 methods plus 32 deployment methods**, with zero failures/errors/skips
on host Python 3.13.5. Deployment tests use temporary fixtures and simulated
imports/mounts. Default/help and invalid argument tests execute only the shell
wrapper before any ROS sourcing. The opt-in execution test mocks execv and
checks the sealed in-memory snapshot; no Gateway process starts. Python 3.10
grammar and shell syntax are checked offline; Python 3.10 execution is unverified.

**Offline tests: PASS. Docker image build: NOT_RUN. Gateway runtime E2E: NOT_RUN.
Backend production E2E: NOT_RUN.** Independent review and separate build/deployment
approval remain required. Existing Agent/Gateway protocols, Backend ownership,
navigation/geofence, hardware/camera/vision, credentials, and all five shipped
flags are unchanged. No commit/push, branch switch or automatic startup is made.
The unrelated untracked `tructure"` is preserved. Rollback before deployment is
to leave these new artifacts unused; no live service or data rollback is needed.

### ROBO-OPS-02-FIX-01 evidence and disposition

FIX-01 adds a fail-closed build preflight, strengthens storage alias/race
validation, and retains all 126 prior test methods. Synthetic mount fixtures
now use their temporary directory's actual device number so descriptor/device
agreement is tested. The existing Dockerfile guard test now uses the approved
reference and also rejects a different syntactically valid digest.

New regressions cover approval/identity/platform/digest failures, empty
RepoDigests, invalid/missing builders, unsupported driver/store evidence,
remote/unresolved endpoints, no build invocation even with explicit opt-in,
default no-query behavior, metadata parsing and error redaction. Storage cases
include duplicate source binds, parent/child backing roots, configured suffixes,
same-inode aliases, distinct same-filesystem siblings, malformed mountinfo,
hidden descendant mounts, device disagreement, symlink/directory/permission
replacement, changed mount snapshots and descriptor cleanup. Docker command
execution is mocked; filesystem changes are confined to temporary fixtures.

On 2026-10-17 the focused unittest discovery command passed **160 methods:
all 126 prior methods plus 34 new regressions; 0 failures, 0 errors, 0 skips**,
in 1.814 seconds on host Python 3.13.5. Both shell scripts passed `bash -n`.
Embedded Python and deployment tests passed Python 3.10 grammar parsing.
Tracked and scoped untracked whitespace checks passed. SHA-256 comparison of
817 protected baseline files, including unrelated `tructure"`, found no changes.
No prior test method was removed; existing expectations were strengthened for
the exact approved digest and descriptor/device agreement. An initial sibling
fixture changed both backing roots and mount targets; it was corrected to alter
only the backing-root field before the passing run.

Overall build disposition is **BLOCKED**, even when offline tests pass, because
no reviewed builder-local-only immutable input/resolver mechanism is available.
Empty RepoDigests fails closed. No real preflight/Docker query, image build,
Gateway/ROS execution, hardware access or state migration was performed by
FIX-01. Restart, rollback, migration compatibility, singleton ownership and DDS
isolation retain the gates above. Python 3.10 grammar/API inspection is static;
actual Python 3.10/image compatibility remains unverified.

### ROBO-OPS-02D-FIX-01 parser and memory-controller diagnostics

The following live-host diagnostics are previously recorded evidence, not
observations repeated in this Codex handover session.

On 2026-10-18 the parser accepted the live Docker 29.8.0 / Buildx 0.37.1 /
BuildKit 0.33.0 default docker-driver builder, endpoint `default`, running on
`linux/arm64`. Exact approved image ID, repository digest association and daemon
store validation also completed. The inspection-only wrapper returned **exit 2**:

```text
GATEWAY_BUILD_BLOCKED; BUILDER_LOCAL_ONLY_UNPROVEN; NOT_BUILT
```

This is the expected safety disposition, not READY_FOR_BUILD or build approval.
No Docker build/run/start/stop/restart/exec, registry request, Gateway/ROS
execution or host configuration change occurred. Buildx client initialization
was confined to private disposable directories; runtime storage and the user's
Docker configuration were untouched.

Read-only host evidence identifies a boot-time memory-controller disablement:

| Evidence | Observation |
|---|---|
| `/proc/cmdline:1` | Contains `cgroup_disable=memory`. |
| `/sys/fs/cgroup/cgroup.controllers:1` | `cpuset cpu io pids`; memory absent at the root. |
| `/sys/fs/cgroup/cgroup.subtree_control:1` | `cpuset cpu io pids`; no memory controller to delegate. |
| `/proc/cgroups:1` and following rows | No memory subsystem entry. |
| `/boot/config-6.18.39+rpt-rpi-2712:185` and `:188` | `CONFIG_CGROUPS=y`, `CONFIG_MEMCG=y`. |
| `/usr/src/linux-headers-6.18.39+rpt-rpi-2712/.config:189` | Matching kernel headers also specify `CONFIG_MEMCG=y`. |
| `/boot/config-6.18.39+rpt-rpi-2712:577` | `CONFIG_CMDLINE_FROM_BOOTLOADER=y`. |
| Kernel / daemon metadata | `6.18.39+rpt-rpi-2712`, AArch64; cgroup v2, systemd cgroup driver. |
| Docker info | `MemoryLimit=false`, `SwapLimit=false`; explicit warnings for both. CPU period/quota, shares, cpuset and PID limits report support. |
| `/boot/firmware/cmdline.txt:1` | Does not contain `cgroup_disable=memory`; editing this file alone cannot be assumed sufficient. |
| `/boot/firmware/config.txt:23` and `:34` | Automatic initramfs selection and 64-bit mode; no explicit memory-cgroup override present. |
| `/boot/firmware/bcm2712-rpi-5-b.dtb`, binary `/chosen/bootargs` property | Contains the same `cgroup_disable=memory` default; the live device-tree bootargs also contain it. The live model/compatible metadata identifies Raspberry Pi 5 Model B / BCM2712. |

The kernel was built with memory-cgroup support, but the effective boot arguments
disable it. This is not merely a missing write to a parent's subtree-control
file. No runtime subtree write, Docker restart or systemd MemoryMax setting can
restore a controller disabled during kernel initialization. No such action was
attempted. The read-only mount flags visible in this review environment do not
explain the host daemon's missing controller; the effective boot arguments and
kernel configuration do.

Enabling host memory enforcement requires a separately approved maintenance
window: review the firmware/device-tree and effective boot-argument chain, back
up the boot configuration, choose a supported correction so memory is no longer
disabled, reboot, and verify controller availability, delegation and Docker
capabilities before a separately authorized enforcement test. The packaged DTB
is evidence, not an instruction to edit that binary. No kernel rebuild is
indicated by the available configuration evidence. Reboot would interrupt the
robot and running services; an impact-free live enablement is unavailable.

CPU quotas/cpusets and PID limits constrain their own resources, **not aggregate
RAM**. Swap availability, free-memory monitoring, lower parallelism and nice
levels do not provide a hard memory boundary. Systemd MemoryMax and Docker memory
limits depend on the missing controller. Per-process address-space limits are
not an aggregate physical-memory cap for BuildKit's process tree; limits applied
only to the Docker CLI do not constrain daemon-side build workers. No equivalent
safe local RAM isolation has been demonstrated. A VM with reserved memory would
need separate capacity and lifecycle review on this shared host.

An external ARM64 build host is the safer fallback for preserving robot uptime,
provided it has verified memory-controller support, adequate capacity and an
approved isolated builder. Transfer of the exact approved base and verified
context, digest/provenance checks and resolver/network policy require separate
authorization. The current wrapper intentionally supports only this local
default builder; remote execution is not enabled by this patch.

The offline suite passes **171 methods: all 160 prior methods retained plus 11
new regressions**, with zero failures/errors/skips on Python 3.13.5. New cases
cover the realistic builder output, informational metadata, identity/alias
conflicts, section spoofing, unsupported endpoints/platforms, missing fields,
control characters, private client-config cleanup, and mount-path validation.
The two malformed mount fixtures now preserve the device and remaining required
fields; an additional regression proves traversal and invalid escapes reach
`mount_path` rather than failing earlier on record shape. Both Gateway scripts
pass `bash -n`; operations Python and both embedded programs pass Python 3.10
grammar checks. Actual Python 3.10 execution remains unverified. Git whitespace
checks pass. At that diagnostic checkpoint, the staged payload/manifest and
unrelated untracked `tructure"` remained unchanged; no release was prepared.
The reviewed fix was subsequently committed as
`9367fff32a42625edc9dec407154c4bcf70defaf` in this handover session.

Remaining build gates are an approved memory-isolation plan, strict resolver
isolation or explicit controlled-network approval, and a separately reviewed
execution path that does not silently bypass the wrapper's final block.

### ROBO-OPS-02E Mac-to-Pi Gateway image deployment handover

Recorded on 2026-10-18. **Evidence source:** the deployment results and identifiers
below are user-supplied terminal evidence reported as verified. This Codex session
did not repeat the Mac build, export, transfer, Pi import or live image/container
inspection; deployment PASS here records that supplied evidence.

On a MacBook Pro M4 Pro using Docker Desktop Linux ARM64, the Gateway image was
successfully built through an explicitly approved Mac-local temporary Dockerfile
differing from the repository Dockerfile only in `FROM`. The original repository
Dockerfile remained unchanged. Seven pinned Python wheels installed offline,
the ROS 2 `robot_gateway` colcon build passed, and image import verification passed
without starting Gateway. Base-layer prefix verification passed: 12 base layers
and 24 Gateway layers.

| Artifact / identifier type | User-supplied value |
|---|---|
| Gateway tag | `gfa26se22-hsmibot-gateway:mac-m4pro-local-base-01` |
| Mac BuildKit image/index ID | `sha256:6098eba4a7883218ab42535e2b6cdafac9ac44cba4e28adbc22b9b0a0c407683` |
| Exported image config digest | `sha256:b430cdb3fe70ea7a3a63e1c3f5ac242ecfc39eb6ace8a4d766d831c1d702d44b` |
| Imported Pi image manifest ID | `sha256:78e30d9e5155fefd30c0a6d111b4c4764f282cdb55653fcea7eee7a08a8b4e31` |
| Archive SHA256 | `9df662a1edf9050f4d62c89477a5e356c4a6b63e1894ae041f52a5b1612d622a` |

These identifiers describe different objects and are not interchangeable. The
archive imported successfully on the Pi and the Gateway tag was assigned.
All 24 ordered RootFS layers matched between Mac and Pi, and critical runtime
fields matched. Eleven additional Docker Config differences were missing/default
metadata fields; **raw Config equality is not claimed**. Final image transfer
verification: **PASS**, according to the supplied terminal evidence.

The supplied Pi evidence reports the ROS container unchanged and intentionally
exited. No Gateway container was created and **Gateway was NOT started**.
**Backend production E2E remains UNVERIFIED.** This completes image delivery for
this artifact, not runtime activation or production acceptance.

This approved temporary build does not establish a general solution to the
original Dockerfile's digest-based build guard or builder-locality/resolver
isolation. `gateway-build.sh` remains fail-closed for both `--preflight` and
`--build`; its final block is unchanged. No future build bypass is authorized.
The Pi memory-controller limitation recorded above remains unresolved.

**Direct verification in this Codex session:** complete diff review against
starting HEAD `9d0beca`; `PYTHONPATH=ops python3 -B -m unittest discover -s ops/tests -v`
passed **171 tests in 1.958 seconds: 77 deployment tests and 94 passive-inspection
regressions, 0 failures, 0 errors, 0 skips**, on Python 3.13.5. All 160 prior test
methods remain, with 11 added. Both Gateway shell scripts passed `bash -n`;
operations Python and both embedded programs passed Python 3.10 grammar parsing;
Git whitespace checks passed. Actual Python 3.10 execution was not repeated here.
The tests verify shipped production flags remain disabled and existing contracts
remain intact. No Docker commands, Gateway/Agent/ROS execution, hardware tests or
boot configuration changes were performed in this session. Additional pytest
suites were not run because pytest is unavailable in the host interpreter.
The unrelated untracked `tructure"` was preserved; no image, archive, wheel or
local evidence directory is included in these commits.

**ROBO-OPS-03 preparation only:** review process ownership and singleton policy,
explicit manual lifecycle authority, failure/cleanup behavior, persistent mount
and UID permissions, state backup/migration compatibility, DDS/domain isolation
and resource limits before runtime work. Backend authentication/readiness and
production E2E remain open gates. All Gateway production flags remain disabled.
At that ROBO-OPS-02E checkpoint, ROBO-OPS-03 implementation and Gateway
activation had not begun. The passive-only 03A addition is described below.

## ROBO-OPS-03A: passive process supervision

This addition implements an observation-only assessment for exactly one robot.
It adds no process manager, recovery loop, daemon, service, scheduler or active
lifecycle command. **NO_RUNTIME_ACTIVATION; NO_CONTAINER_MUTATION;
NO_BACKEND_E2E_CLAIM.** All five shipped Gateway production flags and the
`gateway-build.sh` final block remain unchanged. Active lifecycle design and
implementation are reserved for a separately approved **ROBO-OPS-03B**.

### Targeted audit and ownership findings

**VERIFIED** below means static repository source review in this Codex session,
not live Docker/ROS verification. The intentionally stopped ROS container and
absence of a Gateway container are user-reported baseline facts, not newly
observed deployment evidence. No live Docker or hardware query was run here.

| Disposition | Source | Finding |
|---|---|---|
| VERIFIED | [existing inspector](../../../ops/robot_ops/inspection.py), `Inspector.container/processes`, `_process_role`, `_process_stat` | Doctor/status/plan use selected container metadata, Docker top membership and host `/proc` PID/start-tick checks. Matching argv identifies candidates, not an authorized owner. Reads are bounded; PID races, partial scans and stale data prevent a positive singleton result. |
| VERIFIED | [Agent entrypoint](../../../ros2_ws/src/robot_agent/robot_agent/agent_node.py), `main`; [console registration](../../../ros2_ws/src/robot_agent/setup.py) | `robot_agent_node` initializes ROS, constructs the Agent and spins; normal teardown closes/destroys the node. No ownership lease is established by these entrypoints. |
| VERIFIED | [Gateway entrypoint](../../../ros2_ws/src/robot_gateway/robot_gateway/node.py), `main`, `GatewayNode.__init__/close`; [launch file](../../../ros2_ws/src/robot_gateway/launch/gateway.launch.py) | Gateway can be launched directly or by ROS launch. Construction opens Store, starts a worker and subscribes to `/robot_agent/step_result` even when features are disabled. Cleanup closes the worker/store on the implemented paths; passive inspection cannot prove cleanup completed. |
| VERIFIED | [Gateway store](../../../ros2_ws/src/robot_gateway/robot_gateway/store.py), `Store.__init__/_schema`; [worker](../../../ros2_ws/src/robot_gateway/robot_gateway/worker.py), `start` | Default state is `/home/ubuntu/share/robot_gateway/state`, with `queue.sqlite3`, WAL/SHM and `worker.lock`. Store creates state, enables WAL and can migrate schema; Worker takes a per-state-directory lock and performs recovery. This lock is not a robot-wide Agent/Gateway singleton and does not cover a second state directory. 03A never imports these runtime modules or opens their databases/locks. |
| VERIFIED | [Gateway launcher](../../../ops/container/gateway-entrypoint.sh); [Dockerfile](../../../docker/robot-gateway.Dockerfile) | Default/help do not start Gateway. Explicit `--run` exists but is not called by 03A. Image ENTRYPOINT/CMD do not establish a process owner, a container restart policy or deployment approval. |
| VERIFIED | [legacy helper](../../../start_hsmibot.sh); [legacy service](../../../ros2_ws/src/bringup/scripts/start_app_node.service) | The helper starts/executes into the ROS container and must not be used for diagnostics. The broad bringup service declares `Restart=always`, `RestartSec=30`, `KillMode=mixed`; source presence does not establish installation or current service state, or ownership of Agent/Gateway. 03A does not invoke either. |
| VERIFIED | [architecture baseline](architecture.md); [bringup](../../../ros2_ws/src/bringup/launch/bringup.launch.py); [Gateway launch](../../../ros2_ws/src/robot_gateway/launch/gateway.launch.py) | Historical ROS container network/IPC modes are host. Bringup has empty namespace/use_namespace false; Gateway has an absolute Agent result topic. Reviewed entrypoints do not establish an isolated DDS domain or approved participant set. No environment, namespace, network or DDS setting is changed by 03A. |
| UNVERIFIED | Repository has no reviewed authority/lease record or immutable authorized container identity | Current operator/parent manager, exclusive right to control either process, live restart policy, effective process environment, DDS peers and crash history cannot be established here. A UID or container name is not authority. |
| PROPOSED | [supervision policy](../../../ops/robot_ops/supervision.py), `GATES`, `Supervisor.inspect` | A later approved lifecycle must bind exactly one authorized Agent and one authorized Gateway to immutable container/process identities and fresh authority evidence. 03A implements only candidate observations and blockers; authority enrollment/control is stopped at this missing evidence source. No Gateway container name is invented or approved. |

Launching the same entrypoint twice, launching via different shells/ROS launch,
using different Gateway state directories, or adding another container/host/DDS
participant can produce duplicates. The named ROS-container scan catches only
the audited executable/script forms; `python -m`, renamed binaries, other host
processes and remote DDS participants are not exhaustively identifiable. Hence
global singleton and process ownership always remain **UNVERIFIED** in 03A.

### Assessment policy and states

The new `supervise` subcommand has its own schema, identified by
`report_kind: passive_supervision`, `schema_version: "1.0"`. Existing
doctor/status/plan schemas, profiles, capability aggregation and exits are
unchanged. Supervision takes no profile, owner or lifecycle arguments.

| State | Meaning and limit |
|---|---|
| `IMAGE_READY` | Fresh local image metadata resolves the specified 02E tag as Linux/ARM64. Availability only: immutable manifest/config association, import behavior and runtime readiness are not established by this query. |
| `PROCESS_STOPPED` | Fresh stable created/exited ROS-container evidence, or no matching candidate in a complete fresh running-container scan. This is scoped to that container; absence does not prove deliberate shutdown, global absence or Backend command readiness. |
| `PROCESS_RUNNING` | Exactly one matching candidate with a live process state, stable start ticks and complete fresh container scan. Ownership, health, application readiness and control authority remain unverified. |
| `READINESS_UNVERIFIED` | Evidence is unavailable, malformed, stale, contradictory or insufficient. Counts are null when absence/singleton cannot be established. No readiness or recovery authority follows. |
| `BLOCKED` | An observed stop, missing ROS container, duplicate candidate, unreviewed extra container, failure, restart history/policy, image/user mismatch or unsafe container state prevents readiness. |

Policy uses the existing `gfa26se22-hsmibot-ros` name and the previously recorded
ROS base image ID. Its accepted image references are the historical `aurora930`
tag, approved digest reference or exact image ID; configured user must be
`ubuntu`. Different values block rather than authorizing a replacement. The
Gateway image query uses only `gfa26se22-hsmibot-gateway:mac-m4pro-local-base-01`;
wrong platform/tag blocks. A missing/unreadable image remains unverified. The
02E BuildKit/index, config and Pi manifest identifiers are not equated.

The complete local Docker container inventory must contain only the known ROS
container for an unconflicted observation. Every additional container, including
a renamed clone or a future Gateway container, is **unreviewed and BLOCKED** until
a later explicit policy review. This conservative rule does not label an
unrelated service as an Agent/Gateway duplicate or authorize inspecting its
processes. Inventory failure cannot prove absence of duplicates.

More than one matching Agent/Gateway candidate blocks. Zero candidates in a
complete running-container scan blocks the relevant process. A stopped ROS
container blocks command readiness even when its exit was intentional and its
Gateway image is available. Stop intent remains unverified by the CLI.

A nonzero exit/OOM/dead container and nonzero Docker restart count require
review and block. Any configured restart policy other than `no` also blocks:
03A approves no automatic recovery. Zero restart count does not prove no crash
or manual restart. Without a durable identity/start-time baseline, earlier
container recreation and process crash/restart history remain unverified.
Changes to inspected container ID, start/finish times, restart/configuration
fields or inventory during collection withdraw process counts/identities;
container stability failure blocks. Nothing is restarted or signaled.

Missing/old ownership evidence has no fallback to PID, UID or process count.
All authority, global singleton, restart history, effective configuration, DDS,
persistence/migration, resource, image-identity and Backend gates stay unverified.
`command_ready` and `control_authorized` are always false; `actions` is empty.
Overall assessment is `BLOCKED` (exit 2) if an observed blocker exists, otherwise
`UNVERIFIED` (exit 3). It cannot return operational readiness/PASS. Invalid
arguments return 64, unexpected internal errors 70, and help 0; failures retain
the separate fail-closed JSON shape with controlled error codes.

### Read-only diagnostics and collection boundary

From the repository root:

```bash
python3 -B scripts/robot-ops supervise --help
python3 -B scripts/robot-ops supervise
python3 -B scripts/robot-ops supervise --json
```

Only help was exercised without fixtures in this session. The other commands
perform passive queries when invoked by an operator; they were tested here only
with synthetic injected systems. No Gateway verification/run command, ROS node
query or state-reconciliation utility is part of this diagnostic workflow.

The supervision runner adds exactly four fixed argv forms on the pinned local
Docker socket: all-container inventory (`container ls --all --no-trunc`),
selected-field inspection of the named ROS container, selected-field image
inspection of the fixed Gateway tag, and the existing named-container `top`.
No arbitrary target/filter/format can come from CLI arguments. The original
inspector retains its original two-command allowlist. Both runners share the
existing sanitized environment, 3-second query timeout, 64 KiB combined-output
cap and owned-probe cleanup. Cleanup can terminate only its Docker CLI child,
never a container or observed process. No bootstrap, exec or mutation is allowed.

Collection uses the existing 8-second scheduling budget, 30-second maximum
evidence age, 128 process limit and bounded regular-file `/proc` reader.
Inventory is also capped at 128 containers. Running-container process checks
are fenced by container inspections and inventories before/after; positive
states are withdrawn if collection evidence ages before report assembly.
This is a bounded point-in-time observation, not an atomic snapshot, durable
lease or background monitor. JSON exposes selected process IDs/start ticks and
safe container state/contract booleans; raw argv, environment, credentials,
unreviewed container names and external error text are not serialized.

### Gates before ROBO-OPS-03B or Gateway activation

Approve an actual authority/ownership data source and immutable identity binding,
the intended single-container versus separate-Gateway-container topology, and
manual lifecycle/failure/cleanup semantics before writing active control. Review
normal teardown and crash behavior separately; observation PIDs are not signal
authority. No automatic recovery is allowed by this patch.

Independently approve persistent state/media mounts, UID permissions, backups,
schema migration/rollback compatibility and singleton enforcement before any
Gateway startup. Disabled flags do not prevent Store creation/migration,
worker recovery or ROS subscriptions. Database inspection that constructs Store
is not passive and is excluded.

Establish effective DDS domain/RMW/namespace, participant visibility and isolation
without silently changing them. Review actual resource limits and contention;
the previously recorded Pi boot-time memory-controller disablement remains an
open limit, with no boot change or reboot performed. CPU/PID limits alone do not
establish aggregate RAM enforcement. Builder locality/digest guards remain
fail-closed. Authenticated Backend readiness and production E2E remain
**UNVERIFIED**; Backend still owns `LOG_EVENT` and `PUSH_ALERT`.

### Offline evidence

On host Python 3.13.5, `PYTHONPATH=ops python3 -B -m unittest discover -s ops/tests -v`
passed **208 tests: all 171 existing tests plus 37 supervision tests; 0 failures,
0 errors, 0 skips**. New tests cover stopped/missing/single/duplicate processes,
extra containers, crash/restart and configuration evidence, malformed/contradictory
Docker responses, PID races, incomplete/stale observations (including late
expiry), missing ownership/DDS/persistence evidence, runner allowlists, JSON/human
output, errors/redaction and a write/spawn guard. All evidence uses mocks and
synthetic fixtures. Live Docker format compatibility and live process/runtime
acceptance remain unverified. No pytest installation or hardware tests were
required. Python 3.10 grammar and shell syntax are checked statically; actual
Python 3.10 execution remains unverified.

## Following patches and release gates

- **ROBO-OPS-02:** derivative image/launcher and offline evidence above; image
  build/import/transfer completed for the specific ROBO-OPS-02E artifact according
  to user-supplied evidence above. General builds, runtime activation and
  production acceptance remain gated.
- **ROBO-OPS-03A:** passive supervision implemented and tested offline above;
  ownership and deployment readiness remain unverified.
- **ROBO-OPS-03B:** active manual lifecycle, authority, singleton enforcement and
  safe failure/cleanup remain gated. Observation PIDs are not signal authority;
  unknown Agent execution state must block unsafe shutdown assumptions.
- **ROBO-OPS-04:** review explicit stationary capability orchestration and fresh
  data checks, starting with isolated synthetic tests. Physical sensing/camera
  acceptance requires separate approval; navigation remains excluded.

Backend endpoints/authentication, uncertain-command reconciliation, actual
readiness and navigation safety retain the open gates in
[integration handover](integration-handover.md),
[deployment/recovery](deployment-and-recovery.md),
[open issues](open-issues.md) and
[navigation limits](navigation-map-limitations.md). This tool closes none of
those production or physical-safety gates.
