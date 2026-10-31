# MANUAL_CONFIG_SYNC_OFFLINE_PASS

Date: 2026-10-30. This is an offline implementation result. No live database migration, broker/VPS deployment, Pi, ROS graph, physical START measurement, AMCL localization or motor navigation acceptance is claimed.

## Implemented behavior

- **BE:** meaningful Map/Zone/Endpoint saves increment desiredVersion without creating requests or publishing. OWNER Sync Now stores a frozen UUID request and snapshot. Gateway-key APIs recover/claim/download/ACK; idempotency, map identity, actual appliedVersion and failure persistence are enforced. V48 is additive. House/Robot locks, a durable SYNCING fence and frozen Mission target snapshots protect active Missions; Map detach/deactivation is blocked during apply.
- **Robot:** existing FULL MQTT Gateway receives a small QoS1 hint, recovers only existing manual requests, downloads through authenticated verified HTTPS, validates the pinned official map and geometry, then swaps the actual WorldModelStore/ZoneManager at idle. SQLite atomically stores active/previous snapshots and the ACK outbox on the existing persistent mount. Duplicates, timeout, restart and ACK retry preserve correct state. Configuration never sends a goal; START/localization, leases, watchdogs and cancellation remain independent gates.
- **Web:** existing real mapping CRUD remains the SAVE path. A compact panel shows real map/desired/applied/request/result/error and OWNER Sync Now. Save only refreshes GET status. Pending requests are tracked to terminal; unmount/House switch aborts, timeout/error ends polling with a visible retry control. Sample maps have no Robot Sync button. A pre-existing WorkflowPanels generic inference error was corrected to make TypeScript validation pass.
- **Contracts/deployment:** identical notification/request/snapshot/ACK/status fixtures in all repos. Narrow MQTT ACL templates, broker checksum/preflight, FULL subscriptions, private env/key/CA mounts and persistent status logging are prepared. No live configuration was applied.

## Verification

| Suite | PASS | FAIL | SKIP / excluded |
| --- | ---: | ---: | --- |
| BE `./mvnw -q test`, Java 21 | 208 | 0 | 101 opt-in/external tests skipped; 309 total |
| Robot Ops/Gateway/Broker portable regression | 579 | 0 | 9 skipped; 49 known failing macOS/worktree parent nodes deselected |
| Robot Agent non-ROS regression | 256 | 0 | 2 confirmed `/proc` baseline tests deselected; 10 ROS-dependent files not collected |
| Web `npm run test:config-sync` | 11 | 0 | 0 |
| Web `npm run lint`, `npm run build` | PASS | 0 | Existing large-bundle advisory only |
| Cross-repository fixtures | PASS | 0 | All five files byte-identical; BE projection/hash and DTO tests; Robot parser/consumer; Web status contract |

Robot adds **32 config-sync tests**, included in the 579 above. They exercise a real temporary verified HTTPS server/key, actual parser/World Model, SQLite restart/outbox and transaction rollback, busy/idle boundaries, duplicates, wrong map/schema/geometry/occupancy, failed download, downgrade/conflict, deletion and actual FULL navigation admission with a fake Nav2 adapter. Sync itself never dispatches a goal. BE has 13 focused configuration tests, plus existing navigation/mapping/OpenAPI regressions. OpenAPI JSON/YAML, examples/security and Swagger UI access pass. Shell syntax, Python compilation and Git whitespace checks pass.

The raw macOS Ops/Gateway/Broker suite was compared with Robot base `cb87357679b1af1665c168c2cf9826ee26683760`: **the exact same 49 failing parent nodes**, reported by pytest as **88 failures including subtests**, due to Linux `/proc`, O_PATH/pidfd and a Git-worktree `.git` assumption. Both Agent `/proc` failures were also reproduced on that base. No runtime checks were weakened to hide them. See [curated baseline evidence](manual-config-sync-baseline.json). The original offline verification did not run Linux CI; the platform exclusions are not Linux passes. Publication CI results are available in the PR checks.

Representative commands:

```bash
# BE, isolated H2; PostgreSQL remains opt-in and is not started
JAVA_HOME=$(/usr/libexec/java_home -v21) ./mvnw -q test
# Web (install dependencies in this worktree first)
cd web
npm run test:config-sync
npm run lint
npm run build
# Robot, no ROS/broker/hardware; HTTPS tests bind loopback only
TMPDIR=/private/tmp PYTHONPATH=ops:ros2_ws/src/robot_agent:ros2_ws/src/robot_mqtt_gateway \
  python -m pytest -q ros2_ws/src/robot_mqtt_gateway/test/test_config_sync.py
```

The broader Robot commands follow `.github/workflows/robot-offline-tests.yml`; on macOS, deselect exactly the baseline nodes listed in the evidence rather than weakening their Linux checks. Agent test collection excluded the same ten ROS/linter-dependent files named in that workflow, plus the two reproduced macOS `/proc` tests. No dependencies or network services need be fetched by these test runs once the documented environment is installed.

## Git and review

All repositories use separate local `feat/manual-config-sync` branches/worktrees:

| Repository | Worktree | Initial implementation base |
| --- | --- | --- |
| BE-HSMIBot | `/private/tmp/hsmibot-manual-sync-be` | `c944f15` |
| HSMIBot | `/private/tmp/hsmibot-manual-sync-robot` | `cb87357` |
| FE-Web-HSMIBot | `/private/tmp/hsmibot-manual-sync-web` | `00b9c5c` |

The Robot branch contains prerequisite `e57f157` and its later offline fixes through `cb87357`. Original working directories, existing worktrees, unrelated private files and `tructure"` were preserved. No Mobile changes. A subsequent user request authorized retesting, pushing these feature branches and opening PRs against main. Deployment and merging are outside this publication. Final commit hashes, PR links and working-tree results are recorded in the delivery message. [Changed files in this repository](manual-config-sync-files.json).

## Contract examples and later live acceptance

See [API/MQTT contract, persistence, credentials/mounts and physical-test runbook](manual-configuration-sync.md), including [snapshot](contracts/config-sync-v1/snapshot.json), [manual request](contracts/config-sync-v1/request.json), [Robot ACK](contracts/config-sync-v1/ack.json) and [FE status](contracts/config-sync-v1/status.json).

Supported zones are semantic World Model metadata, not new Nav2 keepout/speed enforcement. No dynamic Nav2 map replacement, START synchronization or Face sync. After review, deployment still requires controlled V48 migration, MQTT ACL rollout, HTTPS/key provisioning and physical acceptance with motor power disabled initially. Sync APPLIED does not establish localization or permission to move.

## Reverification before PR publication — 2026-10-30

- BE: 309 total, **208 pass / 0 failure / 0 error / 101 skip**, Java 21 and H2; no live database.
- Web: **11 pass**, TypeScript and production build pass. Its feature commit was rebased onto `main` (`ca07883`) and retested; the independent Nav2 plan rendering commit `00b9c5c` remains on its original branch and is excluded from this PR.
- Robot portable Ops/Gateway/Broker: **579 pass / 0 failure / 9 skip**, with the same 49 documented macOS/worktree exclusions; Agent **256 pass**, with the same two `/proc` baseline exclusions and ten ROS-only files uncollected.
- Additional synthetic vision regression: **26 pass**.
- Expanded legacy Gateway suite: **192 pass / 46 failure / 63 setup error / 7 skip** on macOS. All **109 affected test nodes match base `cb87357` exactly**, and that legacy source directory is unchanged. Its SQLite stores require Linux `/proc/self/fd`. These are reproduced platform baseline failures, not new sync regressions. The failed-fixture runners retained threads after saving complete JUnit reports and were stopped during test cleanup. Linux CI runs this suite without the macOS exclusions.
- Five cross-repository fixtures remain byte-identical. No Pi, broker, VPS, production database or motor operations were performed.
