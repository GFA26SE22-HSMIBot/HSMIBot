# ROBO-OPS-01: passive operations inspection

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

## Following patches and release gates

- **ROBO-OPS-02:** review permanent Gateway image/interpreter/dependency
  provisioning. This patch exposes missing observations but installs nothing.
- **ROBO-OPS-03:** review process ownership, singleton enforcement, manual
  lifecycle and safe failure/cleanup. Observation PIDs are not signal authority;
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
