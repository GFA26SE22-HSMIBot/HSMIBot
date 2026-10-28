# Nav2 FULL component loading — offline fix and Pi handoff

2026-10-28. Robot branch `feat/mqtt-full-bringup`, baseline `697479e`.
Backend is read-only and unchanged. No Pi/SSH/Docker/broker/serial access, DDS
node creation, Nav2 goal, motor publication or physical test was performed.

## A. Root cause and limits

Confirmed in the old source: `bringup.launch.py` included two independent
`LoadComposableNodes` actions targeting the same container. Humble launch_ros
0.19.13 runs each action's `_load_in_sequence` asynchronously, so include order
is not completion order. Each chain is internally sequential, but the two chains
can overlap. Its service readiness/response waits have no overall deadline;
a rejected response logs an error and the chain can continue. Our previous
mock tests inspected remappings, without exercising these asynchronous semantics.

These are verified synchronization/error-handling defects. They are a plausible
contributor to the observed Pi timeout, **not proof of its sole cause**. The
operator's 15-second TimerAction patch/backup exists only on Pi and was not read.
Why that patch loaded only localization, individual C++ constructor stalls,
RMW response loss, plugin installation and the exact Pi launch_ros version
remain live questions. Available RAM does not prove or disprove these causes.

## B. Implementation

Only three production files change, under `ros2_ws/src/navigation/launch/include/`:

- `bringup.launch.py`: one container, one response-ordered loader for both groups.
  Waits for the load service, snapshots requests while their launch scope exists,
  loads localization 3 then navigation 8, and verifies ListNodes names/IDs.
  One monotonic 60-second deadline covers discovery, all loads and final inventory
  (`nav2_load_timeout`, >0 and <=300). Rejection/exception/timeout/incomplete inventory
  aborts the sequence, emits Shutdown and makes LaunchService return nonzero.
  Pending requests are removed/cancelled locally; uncertain loads are never retried.
- `localization.launch.py`, `navigation_base.launch.py`: expose the original
  component descriptions through `composable_nodes(context)`. Standalone child
  entrypoints remain available; combined bringup does not execute their loaders.

No new production helper/package or deployment dependency. The loader reuses
Humble's `get_composable_node_load_request`, rather than replacing parameter/remap
conversion. All **11 original ComposableNode expressions are AST-identical** to
baseline. The registered-map entrypoint, SHA256 checks, map assets/registry,
Costmap inflation, controller settings and all FULL remappings remain unchanged.
Registered FULL still supplies `autostart=false`; loading does not activate
lifecycle, authorize execution or publish a goal. The completion log is
`NAV2_COMPONENTS_LOADED 11/11`, not a Stage A readiness claim.

Tests changed/added: `ops/tests/test_full_map_default.py`,
`test_full_navigation_launch.py`, `test_nav2_component_loading.py`,
`test_nav2_humble_launch.py`.

## C. Executed offline checks

| Selection | Passed | Failed in final selection | Skipped/blocked |
| --- | ---: | ---: | --- |
| Python 3.10 syntax/static | 14 files + AST/config preservation checks | 0 | 0 |
| Navigation loader/assembly + real Humble launch APIs | 29 | 0 | 0 |
| Map registry/SHA/default/package metadata | 19 | 0 | 0 |
| FULL remapping contracts | 4 | 0 | 0 |
| Other portable operations regression | 107 | 0 | 42 Linux-specific inspection methods outside selection |
| Gateway/FULL/motor safety/C8 portable regression | 185 | 0 | 6 Linux procfs/pidfd methods outside selection |
| Isolated WAIT Agent portable regression | 13 | 0 | 2 Linux procfs methods outside selection |
| Optional Nav2 adapter pytest suite | 0 | 0 executed | 7 tests blocked at collection: missing nav2_msgs |

Final clean portable selections: **159 operations + 185 Gateway + 13 Agent =
357 test methods PASS**, no failures/errors/skips within those selections.
The separate 117-test Gateway selection also passed; it overlaps the 185 and
is not added again. Real Humble tests run LaunchService and request conversion
with service/process doubles, guarded against `rclpy.init`, ROS node creation
and subprocess execution. They verify success exit 0, failure/timeout exit 1,
context scoping and cleanup. They do not load C++ Nav2 or prove DDS operation.

Broader runs were actually attempted and are **not PASS**:

- Operations: 228 test methods; 186 successes. 42 methods in the unchanged
  `test_inspection` depend on Linux O_PATH/procfs: 6 failing methods and 36
  erroring methods, producing unittest's **12 failure events + 69 error events**
  including subtests. O_PATH absence causes SAFE_READ_UNAVAILABLE; profile reads
  then fail as INVALID_PROFILES. No safety fallback or assertions were weakened.
- Gateway: 191 methods, 185 successes / 6 errors (pidfd or `/proc`).
- Isolated WAIT: 15 methods, 13 successes / 2 errors (`/proc/self/stat`).
- Adapter pytest initially hit the installed launch_testing/pytest plugin API
  incompatibility. Disabling plugin autoload resolved that discovery issue;
  collection then correctly stopped because this Mac Humble environment lacks
  `nav2_msgs`. No package downloads or fabricated message/runtime PASS.

Commands actually executed from Robot root (existing environments, no installs):

```bash
export ROS_LOG_DIR=/private/tmp/hsmibot-nav2-offline-logs
export TMPDIR=/private/tmp
# Complete changed launch/map selections, then real Humble API tests:
PYTHONPATH=ops:ops/tests /Users/thanhnh/robot_ros/.pixi/envs/default/bin/python -B -m unittest test_nav2_component_loading test_full_navigation_launch test_full_map_default test_registered_map_launch test_active_map
PYTHONPATH=ops:ops/tests /Users/thanhnh/robot_ros/.pixi/envs/default/bin/python -B -m unittest test_nav2_humble_launch
# Broad operations attempt (platform failures recorded above):
PYTHONPATH=ops:ops/tests /Users/thanhnh/robot_ros/.pixi/envs/default/bin/python -B -m unittest discover -s ops/tests
# Final 159 portable operations:
PYTHONPATH=ops:ops/tests /Users/thanhnh/robot_ros/.pixi/envs/default/bin/python -B -m unittest test_active_map test_bringup test_demo_motion_safety test_full_map_default test_full_navigation_launch test_nav2_component_loading test_nav2_humble_launch test_port_boundaries test_registered_map_launch test_stationary_launch test_stationary_runtime test_stationary_wait_agent test_supervision
# Broad Gateway/WAIT attempts, then 117 focused Gateway/motor tests:
PYTHONPATH=ros2_ws/src/robot_mqtt_gateway /private/tmp/hsmibot-c8-pinned-venv/bin/python -B -m unittest discover -s ros2_ws/src/robot_mqtt_gateway/test
PYTHONPATH=ros2_ws/src/robot_agent /private/tmp/hsmibot-c8-pinned-venv/bin/python -B -m unittest discover -s ros2_ws/src/robot_agent/test -p test_isolated_wait_agent.py
PYTHONPATH=ros2_ws/src/robot_mqtt_gateway:ros2_ws/src/robot_mqtt_gateway/test /private/tmp/hsmibot-c8-pinned-venv/bin/python -B -m unittest test_full_navigation test_full_ros_and_transport test_engine test_journal test_protocol test_transport
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=ros2_ws/src/robot_agent /Users/thanhnh/robot_ros/.pixi/envs/default/bin/python -B -m pytest ros2_ws/src/robot_agent/test/test_nav2_navigation.py -q -p no:cacheprovider
# Static checks:
git diff --check
```

The final 185/13 portable reruns used unittest discovery, flattened suites and
explicitly excluded the 6/2 Linux methods identified by the preceding broad
runs; excluded IDs are printed in their logs. Logs and the detailed operations
JSON summary are outside Git at `/private/tmp/hsmibot-nav2-*.log` and
`/private/tmp/hsmibot-nav2-final-ops.json`. Static validation parsed all navigation
launch Python plus the four changed test files with Python 3.10 grammar, compared
all component call ASTs with `697479e`, and checked exact original bytes for
nav2_params.yaml, nav2_controller_dwb.yaml and active-map.json.

## D. Operator deployment — commands below were NOT executed

Keep motor power physically disconnected. Stage A approval does not authorize
Codex to run these commands. No lifecycle activation, MQTT command or goal is
part of this loading check. Do not stop the retained ROS container or the
sensor/RF2O/EKF/static-TF owners.

**Mac, Robot repository:** after the fix commit, archive only the three launch
files. Set PI_SSH to the existing verified SSH alias; no host/user is assumed.

```bash
FIX_COMMIT=$(git rev-parse HEAD)
FILES=(ros2_ws/src/navigation/launch/include/bringup.launch.py
       ros2_ws/src/navigation/launch/include/localization.launch.py
       ros2_ws/src/navigation/launch/include/navigation_base.launch.py)
git archive --format=tar "$FIX_COMMIT" "${FILES[@]}" > /private/tmp/hsmibot-nav2-fix.tar
(cd /private/tmp && shasum -a 256 hsmibot-nav2-fix.tar > hsmibot-nav2-fix.tar.sha256)
: "${PI_SSH:?existing verified Pi SSH alias}"
scp /private/tmp/hsmibot-nav2-fix.tar /private/tmp/hsmibot-nav2-fix.tar.sha256 "$PI_SSH:/tmp/"
```

**Pi:** stop the old owned Nav2 foreground launch with **Ctrl-C** and wait for
its container process to exit. If that terminal is unavailable, first identify
its actual container PID; verify `/proc/<PID>/cmdline` is the owned
`ros2 launch ...hsmibot_registered_map.launch.py` process, then signal only it:

```bash
CONTAINER=gfa26se22-hsmibot-ros
: "${OLD_NAV2_PID:?verified owned launch PID inside the retained container}"
docker exec "$CONTAINER" bash -c 'tr "\0" " " < "/proc/$1/cmdline"' -- "$OLD_NAV2_PID"
# After verifying that exact owner:
docker exec "$CONTAINER" kill -INT "$OLD_NAV2_PID"
```

No broad pkill and no docker stop/restart. If the owner does not exit or
/nav2_container remains, resolve that owned process before starting another.
Do not guess a PID or delete locks/journal to proceed.

**Pi Bash, source update:** set ROBOT_REPO to the existing host Git checkout.
Verify its `ros2_ws` is the source mounted at `/home/ubuntu/ros2_ws` in the
retained container. Stop if the mount points elsewhere. Preserve all Pi edits,
including the 15-second TimerAction workaround, before replacing all three files.

```bash
set -eo pipefail
: "${ROBOT_REPO:?actual existing Pi Robot repository root}"
CONTAINER=gfa26se22-hsmibot-ros
git -C "$ROBOT_REPO" status --short
docker inspect "$CONTAINER" --format '{{range .Mounts}}{{.Source}}:{{.Destination}} {{end}}'
(cd /tmp && sha256sum --check hsmibot-nav2-fix.tar.sha256)
STAGE=$(mktemp -d /tmp/hsmibot-nav2-stage.XXXXXX)
ROLLBACK=$(mktemp -d /tmp/hsmibot-nav2-rollback.XXXXXX)
FILES=(ros2_ws/src/navigation/launch/include/bringup.launch.py
       ros2_ws/src/navigation/launch/include/localization.launch.py
       ros2_ws/src/navigation/launch/include/navigation_base.launch.py)
tar -xf /tmp/hsmibot-nav2-fix.tar -C "$STAGE"
sha256sum "$ROBOT_REPO/ros2_ws/src/navigation/config/nav2_params.yaml" \
          "$ROBOT_REPO/ros2_ws/src/navigation/config/active-map.json" > "$ROLLBACK/config-before.sha256"
for rel in "${FILES[@]}"; do
  mkdir -p "$ROLLBACK/$(dirname "$rel")"
  cp -p "$ROBOT_REPO/$rel" "$ROLLBACK/$rel"
  python3 -c 'import ast,sys; ast.parse(open(sys.argv[1]).read(),feature_version=(3,10))' "$STAGE/$rel"
done
if test -f /tmp/hsmibot-bringup-before-stagger.py; then
  cp -p /tmp/hsmibot-bringup-before-stagger.py "$ROLLBACK/bringup-before-stagger.py"
fi
for rel in "${FILES[@]}"; do install -m 644 "$STAGE/$rel" "$ROBOT_REPO/$rel"; done
sha256sum --check "$ROLLBACK/config-before.sha256"
git -C "$ROBOT_REPO" diff -- "${FILES[@]}"
printf 'Keep rollback directory: %s\n' "$ROLLBACK"
```

The new bringup replaces the TimerAction workaround entirely. Do not merge the
15-second timer into it, restore the old backup over it, reset the repository,
or copy Mac configuration/private files onto Pi. Only the three source files
are deployed; tests/docs need not be copied. Source-mode launch needs no rebuild.

**Pi host, one new owned foreground Nav2 launch:** first check required imports
inside the retained container and no previous nav2_container is present. Source
ROS setup with nounset disabled; `set -u` before setup can fail independently.

```bash
CONTAINER=gfa26se22-hsmibot-ros
docker exec -it -w /home/ubuntu/ros2_ws "$CONTAINER" bash -lc '
  set -eo pipefail
  set +u
  source /opt/ros/humble/setup.bash
  source install/setup.bash
  python3 -B -c "from composition_interfaces.srv import LoadNode,ListNodes; from launch_ros.actions.load_composable_nodes import get_composable_node_load_request"
  ros2 node list
'
# Require no existing /nav2_container before continuing; inspect ros2 component types
# for the nav2_* plugins declared in the three launch files if installation is uncertain.
docker exec -it -w /home/ubuntu/ros2_ws "$CONTAINER" bash -lc '
  set -eo pipefail
  set +u
  source /opt/ros/humble/setup.bash
  source install/setup.bash
  export need_compile=False
  ros2 launch src/navigation/launch/hsmibot_registered_map.launch.py full_navigation:=true
'
```

**Another sourced shell inside the same retained container**, using the same DDS
environment: wait for the loading completion log, then read actual inventory:

```bash
timeout 15s ros2 component list /nav2_container > /tmp/hsmibot-nav2-components.txt
cat /tmp/hsmibot-nav2-components.txt
python3 - <<'PY'
from pathlib import Path
import re
expected={'/'+n for n in ('map_server','amcl','lifecycle_manager_localization',
 'controller_server','smoother_server','planner_server','behavior_server',
 'bt_navigator','waypoint_follower','velocity_smoother','lifecycle_manager_navigation')}
rows=re.findall(r'^\s*(\d+)\s+(/\S+)\s*$',Path('/tmp/hsmibot-nav2-components.txt').read_text(),re.M)
assert len(rows)==11 and len({uid for uid,_ in rows})==11
assert {name for _,name in rows}==expected
print('COMPONENT_LOADING_PASS 11/11 — lifecycle and Stage A E2E remain unverified')
PY
ros2 node list  # require exactly one /nav2_container, no duplicate component names
ros2 lifecycle get /map_server
ros2 lifecycle get /bt_navigator
```

Both lifecycle states should still be unconfigured; activation is a subsequent
operator step, outside this loading patch. Count 11 alone is **not Stage A E2E
PASS**. Operator then owns the map/AMCL/TF, lifecycle, FULL action/publisher,
Bridge graph_ready and no-extra-motor-writer checks with motor power disconnected.
If loading fails, retain the first named component/error and container logs;
do not repeatedly relaunch or increase delays to hide it.

**Rollback:** Ctrl-C only the new owned Nav2 launch, verify its container exits,
then restore the three saved Pi originals (including its prior workaround):

```bash
: "${ROLLBACK:?saved rollback directory from the update}" "${ROBOT_REPO:?actual repository}"
FILES=(ros2_ws/src/navigation/launch/include/bringup.launch.py
       ros2_ws/src/navigation/launch/include/localization.launch.py
       ros2_ws/src/navigation/launch/include/navigation_base.launch.py)
for rel in "${FILES[@]}"; do install -m 644 "$ROLLBACK/$rel" "$ROBOT_REPO/$rel"; done
sha256sum --check "$ROLLBACK/config-before.sha256"
```

The original `/tmp/hsmibot-bringup-before-stagger.py` is preserved separately for
review. Rollback restores the previous state, which had not passed 11-component
loading; it is not a success claim. Restart only with the same single-launch
command after checking ownership. No map/Costmap/credentials/journal restoration
is needed because those files were never changed.
