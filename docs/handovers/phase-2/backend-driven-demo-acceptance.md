# Backend-driven demo: motion authority acceptance gate

Additional SB-01 requirement, 2026-10-20. **Required behavior, not verified
deployment behavior.** This audit and the associated tests are offline only.
No runtime, driver, firmware, contract, production flag or emergency-stop path
is changed. Backend-only new-motion authority remains **BLOCKED / UNVERIFIED**.

The normal demo uses Backend workflows. Terminal/SSH is for `robot-up`,
`robot-status`, `robot-down`, diagnostics and maintenance. Keyboard/joystick
teleoperation and manually published Nav2 goals are not part of demo operation.
No new teleoperation interface is provided.

FULL eventually prepares every configured, verified navigation, camera, sensor
and voice capability. Continuous producers run under approved ownership;
on-demand adapters initialize/open devices when their authorized workflow needs
them. Readiness cannot silently omit any required capability. Bringup itself
must initiate no new movement, goal, patrol, servo positioning or replayed task.

Only a validated, authorized Backend StepRequest routed through authenticated
Gateway admission and the single owned Robot Agent may initiate a new motion
or navigation task. Nav2 and controller outputs are downstream execution of
that task, not independent authority to create another task. Starting a node,
activating a Nav2 lifecycle node, accepting a ROS message, or observing an ONLINE
transport does not grant motion authority. Backend retains NOTIFY/LOG_EVENT/
PUSH_ALERT ownership and frozen StepRequest/StepResult contracts are preserved.

**Independent emergency stop and safe motor-zero remain required exceptions to
new-task admission.** They must remain available without Backend, Gateway or
network connectivity, and must not start/resume motion. Motor-zero and stop are
not teleoperation or new navigation tasks. Existing zero-speed safety behavior
must not be removed to meet a blanket prohibition on actuator writes. Unsolicited
servo positioning/offset changes are a separate startup review. This task does
not execute even a zero-speed hardware command. Driver shutdown zero is source
evidence, not proof of an independent physical emergency-stop circuit.

## Alternate motion source audit

VERIFIED below means inspected source; live presence, isolation, firmware
watchdogs, stop performance and demo acceptance remain UNVERIFIED.

| Surface / source | VERIFIED source finding | Acceptance gap / PROPOSED requirement |
|---|---|---|
| Agent request admission: [Agent](../../../ros2_ws/src/robot_agent/robot_agent/agent_node.py), [Gateway bridge](../../../ros2_ws/src/robot_gateway/robot_gateway/ros_bridge.py) | Gateway publishes `/robot_agent/step_request`; Agent parses the frozen payload and accepts available registered step types. Agent does not authenticate the ROS publisher or carry the Gateway deadline/session into the frozen request payload. | Fence request/cancel topics and DDS participants to the authorized Gateway. Backend must authorize workflow/action/robot before dispatch. Node names, a domain ID or per-manager lock alone cannot enforce exclusivity. |
| Velocity and raw motor ingress: [controller](../../../ros2_ws/src/driver/controller/controller/odom_publisher_node.py), [RRC](../../../ros2_ws/src/driver/ros_robot_controller/ros_robot_controller/ros_robot_controller_node.py) | Controller subscribes to both `cmd_vel` and `controller/cmd_vel`, then publishes motor/servo commands. RRC directly accepts motor and servo topics. Velocity inputs are unstamped Twist; reviewed callbacks do not enforce authorization, age or an execution lease. | Review every resolved namespace/remap and direct motor/servo writer. Require only the approved downstream chain to issue new motion for the current authorized execution. Do not mistake speed clamping for authorization or stale-command rejection. |
| Keyboard/joystick: [keyboard](../../../ros2_ws/src/peripherals/peripherals/teleop_key_control.py), [joystick](../../../ros2_ws/src/peripherals/peripherals/joystick_control.py), [launch](../../../ros2_ws/src/peripherals/launch/joystick_control.launch.py) | Existing nodes publish velocity and can expose servo control. Joystick launch starts joy_node and joystick_control; disabling its servo option still leaves velocity publication. | Exclude these motion paths from demo startup; detect/block unreviewed instances. Do not install a replacement keyboard/manual goal interface. Preserve a separately reviewed independent stop path. |
| App/AI/following/calibration: [apps](../../../ros2_ws/src/app/launch/start_app.launch.py), [LiDAR app](../../../ros2_ws/src/app/app/lidar_controller.py), [line following](../../../ros2_ws/src/app/app/line_following.py), [LLM functions](../../../ros2_ws/src/large_models/large_models/function_call.py), [multi](../../../ros2_ws/src/multi/multi/tf_listen.py) | App, tracking, LLM, multi-robot, examples and calibration sources include velocity publishers outside Gateway/Agent workflow admission. Broad bringup composes app/joystick paths. | Use a reviewed narrow launch graph; exclude alternate task creators. Repository availability does not mean these nodes are running. Live graph/participant evidence is still required before a demo. |
| Nav2 startup/goals: [navigation launch](../../../ros2_ws/src/navigation/launch/navigation.launch.py), [nodes/remaps](../../../ros2_ws/src/navigation/launch/include/navigation_base.launch.py), [Agent adapter](../../../ros2_ws/src/robot_agent/robot_agent/adapters/nav2_navigation.py), [params](../../../ros2_ws/src/navigation/config/nav2_params.yaml) | Launch activates lifecycle nodes (autostart=true); inspected launch code does not dispatch an initial navigation goal. AMCL `set_initial_pose` is false. Agent sends NavigateToPose goals inside move_to_point. Nav2 velocity smoother maps cmd_vel_nav to cmd_vel; assisted-teleop and recovery behaviors are configured. | Verify no startup goals/waypoints, RViz/manual goal clients or unauthorized action clients. Initial pose/localization setup is distinct from a movement goal, but still requires approved map/pose policy. Permit only behaviors belonging to an authorized execution; review assisted teleop exposure. Source absence of a goal call is not live proof of inactivity. |
| Controller initialization: [RRC](../../../ros2_ws/src/driver/ros_robot_controller/ros_robot_controller/ros_robot_controller_node.py), [init pose](../../../ros2_ws/src/driver/controller/controller/init_pose.py), [broad bringup](../../../ros2_ws/src/bringup/launch/bringup.launch.py) | RRC constructor loads servo offsets and sends motor-zero; KeyboardInterrupt handling sends motor-zero. init_pose publishes servo positioning and broad bringup includes it. | Preserve safe zero/stop; review unsolicited servo writes independently. Do not run init_pose or broad bringup as health checks. Independent E-stop and hardware watchdog operation are UNVERIFIED. |
| Stale commands/recovery: [protocol](../../../ros2_ws/src/robot_gateway/robot_gateway/realtime_protocol.py), [journal](../../../ros2_ws/src/robot_gateway/robot_gateway/realtime_store.py), [publication](../../../ros2_ws/src/robot_gateway/robot_gateway/ros_bridge.py) | Protocol validates expiry/TTL/skew; journal and final publication recheck session/deadline. Interrupted commands become NOT_PUBLISHED or DELIVERY_UNCERTAIN rather than automatic replay. Controller/raw motor paths lack equivalent reviewed end-to-end freshness enforcement. Smoother config has velocity_timeout=1.0, covering only that path. | Validate queued/stale goals, late acceptance, old sessions, restart/reconnect and controller output freshness through the whole chain. A Gateway TTL and smoother timeout do not prove raw motor safety or stop a goal already accepted by Nav2. No automatic replay/rearm after uncertainty. |

No live ROS discovery or process sweep was performed for this addendum. The
listed paths are concrete bypass candidates, not an exhaustive attestation of
all publishers, imported binaries, remote peers or deployed launch hooks.

## Cancellation and connectivity findings

Agent cancel requests must match the active workflow and step. NAVIGATE forwards
to the Nav2 adapter; COMMUNICATE can cancel its wait. CONDITION/WAIT and several
other types reject cancellation. Nav2 cancel success reports that cancellation
was accepted; it does not clear the active execution or prove terminal result or
physical standstill. A cancellation timeout/rejection must remain visible.
Goal-send timeout/late acceptance also needs reconciliation; a timeout cannot
prove a goal never became active. The existing Agent lacks durable idle/query
and restart-safe deduplication evidence.

Gateway disarms new publication on disconnected/faulted sessions and rechecks
queued publication at the final gate. The disconnect journal preserves command
uncertainty. **Disconnect does not cancel an executing Agent step or stop motors.**
Consequently, safe active-motion behavior after WSS loss, Backend crash, Gateway
loss, Agent/controller crash or network partition remains **BLOCKED**.

PROPOSED demo policy: deny new tasks immediately when authority/session is lost;
require an independently enforced, bounded safe-stop response for active motion,
with the deadline, local lease/watchdog mechanism and stop evidence explicitly
reviewed before activation. Bound fault detection plus reaction plus actual stop
time, not just the interval after a disconnect callback. Do not depend on a cancel request traversing the lost
connection. Preserve execution uncertainty, do not replay/restart a physical task,
and require explicit reconciliation and new authorization before resuming. This
proposal changes no existing runtime disconnect behavior and is not yet approved.

## Required acceptance evidence before a live demo

All rows remain pending. Begin with isolated fake/staging tests, then separately
authorize controlled hardware acceptance. SB-01 authorizes neither live stage.

| Scenario | Required observation / pass criterion |
|---|---|
| FULL startup | Required component probes pass; zero new navigation tasks, no unsolicited motion/servo positioning, verified inhibit and independent stop active. Prepared sensors/voice/camera do not autonomously trigger tasks. |
| Authorized workflow | One validated authorized Backend request produces only its correlated owned Agent/Nav2 execution; actual result and physical state agree. |
| Alternate sources | Keyboard/joystick/app/LLM/manual Nav2/raw velocity/motor writers cannot initiate motion; unreviewed peers block arming. Checking node names alone is insufficient. |
| Stale/duplicate/wrong identity | Expired, excessive-TTL, future-skewed, stale-session, wrong-robot and unauthorized requests are rejected; queued expiry is rechecked. No movement or replay after restart/reconnect; late goal acceptance is reconciled. |
| Cancellation | Mismatched target rejected; valid cancellation acceptance, terminal Agent/Nav2 result and physical stop measured separately. Rejection, timeout and unsupported types remain explicit; no new task while unresolved. |
| Connectivity/process loss | New admission closes; approved independent safe-stop deadline is met for active motion; uncertainty survives failure. Reconnect never silently resumes or repeats motion. |
| Independent emergency stop | Stop and safe motor-zero work with Backend/Gateway/network unavailable, take precedence over all writers and cannot be undone by queued commands or reconnect. Release alone does not resume motion. Hardware behavior and stop latency require explicit evidence. |
| MINIMAL first E2E | Authenticated correlated CONDITION/WAIT result and durable ACK, with physical task admission excluded. This proves neither navigation nor emergency-stop readiness. |

The CLI exposes motion-authority and connectivity-loss BLOCKED gates and
emergency-stop, freshness and cancellation UNVERIFIED evidence. SB-02A separates
FULL physical-motion acceptance from MINIMAL: those FULL-only gates are marked
not required for MINIMAL, which instead requires proved WAIT-only admission and
actuator isolation. Command freshness remains required for both. See the
[MINIMAL GO/NO-GO assessment](minimal-bringup-go-no-go.md).
It cannot attest enforcement from a running process or an image. Both ready
booleans and control_authorized remain false. `robot-down` remains an offline
stub; it is not an emergency-stop mechanism.

Offline validation exercises named source definitions only, with fake sessions,
publishers, stores, goal handles and Agent state. It covers deadline rejection,
last-moment publication fencing, uncertainty on disconnect, cancellation target
matching and acceptance-versus-termination semantics. It imports no ROS/Gateway/
Agent runtime module and opens no database/device/socket. Schema, production
authentication, full transport, physical braking and live loss behavior are not
validated by those tests and must not be reported as demo acceptance PASS.

On 2026-10-20 the full stdlib operations regression passed **254 tests: all 240
SB-01 tests plus 14 new source-logic/acceptance-gate tests**, with zero failures,
errors or skips. Python 3.10 grammar, shell syntax and documentation link checks
passed. No live Docker, ROS, Backend, database or hardware query/operation was
performed for this addendum. Actual Python 3.10 execution and physical demo
acceptance remain unverified.

NO_RUNTIME_ACTIVATION / NO_CONTAINER_MUTATION / NO_HARDWARE_ACTIVATION /
NO_BACKEND_PRODUCTION_E2E.
