# T06 Mapping Studio — audit and blocked decision (2026-11-10)

Status: **BLOCKED on an architecture/safety decision.** No mapping runtime code is added by this
branch. This note records the verified source facts and the smallest design that would satisfy
T06 once the decisions below are approved.

## Verified source facts

- SLAM exists only as the legacy launch `ros2_ws/src/slam/launch/slam.launch.py`, which includes
  `launch/include/robot.launch.py`. That include starts the legacy `controller.launch.py`
  (`controller/cmd_vel`, odometry publisher), `joystick_control.launch.py` and `init_pose.launch.py`.
  These nodes are exactly the ones FULL forbids (`FullRos.graph_ready`: `controller`,
  `odom_publisher`), and they drive the motors without `minimal_motor_bridge`,
  `NavigationGate`, the execution lease or `collision_monitor`.
- `slam/slam/map_save.py` calls `map_saver_cli -f map_01` with a fixed name through `os.system`.
- FULL accepts only `OFFICIAL_MAP = map_apartment_20261104.yaml`
  (`robot_agent/start_pose.py`, `robot_agent/configuration.py`,
  `bringup/launch/hsmibot_registered_map.launch.py`). `ops/robot_ops/active_map.py register`
  pins a map by hash from the host CLI only.
- The Gateway container mounts `navigation/config` and `slam/maps` read-only
  (`ops/bringup/hsmibot-containers.sh`) and has no access to systemd. FULL runtime is started by
  `hsmibot-robot.service` (`ops/bringup/robot-up`).

Consequences: Start/Stop Mapping cannot be served by the Gateway, supervised Teleop during
mapping cannot reuse the Backend-authorized FULL motor chain with the existing SLAM launch, and
Apply Map conflicts with the official-map pin.

## Decisions required before implementation

1. Mode orchestration owner on the Pi: a host-side supervisor (systemd unit) that switches between
   `hsmibot-robot.service` (FULL navigation) and a new mapping service, triggered by a validated
   request the Gateway writes into its writable state directory. This is a new privileged,
   network-triggered component.
2. A new mapping bringup graph: stationary sensors + RF2O/EKF + `slam_toolbox` (async) +
   velocity_smoother + collision_monitor + `minimal_motor_bridge` + RRC, without AMCL/map_server/
   Nav2 navigation, and a Gateway graph check for that mode so Teleop keeps its lease/watchdog.
   This needs hardware verification.
3. Map policy: whether Apply Map may change the official map pin (currently code-level), and
   who approves it. After Apply, START must be re-saved for the new map and localization re-verified.

## Proposed minimal design (after approval)

- Mode ownership: `NAVIGATION` | `MAPPING` reported in telemetry; Backend refuses Mapping while any
  Mission/Direct Goal is QUEUED/executing or Teleop is live, and refuses Missions in `MAPPING`.
- Start Mapping never arms motion; Teleop during mapping uses the existing Backend TELEOP path.
- Save Map: `map_saver_cli` to a new unique name (`<name>_<UTC>.yaml/.pgm`), never overwriting,
  validated with `start_pose.pgm()` and the YAML field checks of `active_map.py`.
- Apply Map: only in idle NAVIGATION-stopped state; writes the registry atomically, keeps
  `active-map.previous.json` for rollback, invalidates START/localization so a new Initial Pose +
  confirmation is mandatory (T05 flow).
- FE: Mapping Studio page with mode status, live `/map` preview (needs a map stream contract),
  Teleop panel (existing), Save/Apply/Rollback buttons gated by Backend state.

No Pi map, registry, systemd unit or hardware was changed by this work.
