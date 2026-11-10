# T04 — Costmap, footprint and velocity audit (2026-11-10)

Source audit only. No ROS, Nav2, motor or hardware run was performed; nothing here is evidence of safe
powered motion. Default behaviour is unchanged: the shipped YAML files are not edited and both profiles
below are OFF unless explicitly selected. Offline checks: `ops/tests/test_navigation_tuning.py`.

Files audited: `ros2_ws/src/navigation/config/nav2_params.yaml`, `nav2_controller_dwb.yaml`
(collision monitor parameters live in `nav2_params.yaml`), `navigation/launch/include/navigation_base.launch.py`,
`navigation/launch/include/bringup.launch.py`, `navigation/launch/hsmibot_registered_map.launch.py`,
`bringup/launch/hsmibot_full.launch.py`, `bringup/launch/hsmibot_stationary.launch.py`,
`driver/controller/controller/{minimal_motor_bridge.py,navigation_gate.py}`,
`driver/ros_robot_controller/ros_robot_controller/motor_watchdog.py`, the Gateway Teleop/MOVE_TO_POINT
validators (`robot_mqtt_gateway/full_protocol.py`, `full_ros.py`) and the Nav2 adapter
(`robot_agent/adapters/nav2_navigation.py`).

## 1. Velocity limits per layer

The FULL chain is `controller_server`/`behavior_server`/Gateway Teleop → `/full/cmd_vel_nav` →
`velocity_smoother` → `/full/cmd_vel_smoothed` → `collision_monitor` → `/full/cmd_vel_safe` →
`minimal_motor_bridge` (NavigationGate) → `/full/set_motor` → `ros_robot_controller` (MotorWatchdog).

| Layer | Parameter | Linear (m/s) | Angular (rad/s) | Notes |
| --- | --- | --- | --- | --- |
| MQTT MOVE_TO_POINT contract | `input.max_speed` | (0, 0.20], Gateway default 0.20, Backend default 0.10 | — | Published per goal as an **absolute** Nav2 `SpeedLimit` on `/full/speed_limit` (`percentage=false`) |
| MQTT PATROL_ZONE contract | `input.max_speed` | ≤ 0.20 | — | Same per-leg SpeedLimit |
| DWB `FollowPath` | `max_vel_x` / `max_speed_xy` | 0.20 / 0.20 (`max_vel_y` 0) | `max_vel_theta` 0.5 | `nav2_controller_dwb.yaml` |
| behavior_server | `max_rotational_vel` | — | 0.5 | spin/backup recoveries |
| velocity_smoother | `max_velocity` / `min_velocity` | ±0.50 | ±0.50 | Mechanical ceiling, `max_accel` 2.5 / 3.2 |
| collision_monitor stop zone | `stop_zone` polygon | 0 inside | 0 inside | 0.20 m beyond each footprint edge (±0.35 × ±0.325 m), `max_points: 0` |
| collision_monitor slowdown zone | `slowdown_ratio` 0.4 | ×0.4 inside (0.08 at 0.20) | ×0.4 | 0.33 m beyond each edge (±0.48 × ±0.455 m) |
| Motor bridge clamp | `HSMIBOT_MAX_LINEAR_SPEED` | default 0.20, accepted [0.05, 0.5]; out of range aborts the bridge | — | Scales the planar (x, y) vector |
| NavigationGate | `max_linear_speed`, angular clamp | = bridge value (class default 0.2) | clamp ±0.5 | Lease 0.3 s, command timeout 0.25 s |
| Gateway Teleop | `validate_teleop` / `FullRos.teleop` | hard ceiling 0.5, then `HSMIBOT_MAX_LINEAR_SPEED` of the Gateway (default 0.20) | 0.5 | `linear.y`, `angular.x/y` must be 0 |
| MotorWatchdog | `timeout` 0.35 s, wheel value \|v\| ≤ 2.0 | — | — | Zeroes all four motors when commands stop |

**Effective limit today:** Missions 0.20 m/s linear (the minimum of the MQTT `max_speed`, DWB 0.20 and the bridge
0.20), usually 0.10 m/s because the Backend default is 0.10; 0.08 m/s inside the slowdown zone; 0 inside the stop
zone. Angular 0.5 rad/s everywhere. Teleop 0.20 m/s / 0.5 rad/s.

Consequence for the 0.30 m/s profile: because each goal's `max_speed` (≤ 0.20 by contract) is applied as an
absolute Nav2 SpeedLimit, selecting the DWB 0.30 profile **does not make Missions faster** while the MQTT contract
caps `max_speed` at 0.20. Raising that cap is a separate cross-repository contract change (Backend, schema and
Gateway validator) and is not part of T04. The profile only raises the planner ceiling that the per-goal
limit is taken against.

## 2. Footprint and frames

- Both costmaps use `footprint: [[0.15, 0.125], [0.15, -0.125], [-0.15, -0.125], [-0.15, 0.125]]`, i.e. the
  physical 0.30 m (x) × 0.25 m (y) body **centred on `base_footprint`**; `robot_base_frame` is `base_footprint`
  in both costmaps, AMCL, bt_navigator, behavior_server and collision_monitor.
- Static TF (`hsmibot_stationary.launch.py`): `base_footprint → base_link` (0, 0, 0.07); `base_link → lidar_frame`
  (x = −0.025, y = 0, z = 0.25); the depth camera uses provisional MentorPi URDF extrinsics.
- Where `base_footprint` sits relative to the physical chassis (geometric centre vs. wheel axis) is **NOT verified
  by source**: nothing in the repository measures it. If the real body is offset from `base_footprint`, the
  centred footprint, the collision polygons and the inflation margin are all shifted by that offset. Measure the
  chassis outline and the LiDAR mount against `base_footprint` before relying on any clearance number.
- The navigation rule mentions an approximately 0.30 × 0.20 m chassis; the configured footprint is the more
  conservative 0.30 × 0.25 m. It was not reduced.

## 3. Inflation analysis

- Inscribed radius of the footprint: 0.125 m. Circumscribed radius: √(0.15² + 0.125²) ≈ 0.195 m.
- Current (both costmaps): `inflation_radius` 0.28 m, `cost_scaling_factor` 4.0. Cost decays as
  `252 · exp(−4.0 · (d − 0.125))` (Nav2 InflationLayer) from the inscribed radius to 0.28 m, so free space keeps elevated cost
  0.155 m beyond the inscribed circle. In a doorway of width *w* the centre line is *w*/2 from each wall; with
  0.28 m the whole width of a ~0.56 m opening is inflated and the planner/DWB prefers to avoid or creep
  through it.
- Trial `narrow_passage`: `inflation_radius` 0.25 m, `cost_scaling_factor` 6.0. Still ≥ the circumscribed radius
  (so a rotating robot never enters lethal-adjacent space unnoticed) but decays faster, lowering the cost in
  0.5–0.6 m passages. It does not change the footprint, the lethal/inscribed cells, the collision monitor or any
  speed. Its benefit and its effect on wall clearance are unmeasured until tested on the robot.

## 4. Opt-in profiles (OFF by default)

Selected by `hsmibot_registered_map.launch.py` (used by `hsmibot_full.launch.py`): launch argument first, then
environment, else `default`. `default` passes the shipped files unchanged; a selected profile is written to a
private copy in `/tmp` (the same pattern as the START-pose seed) and the shipped YAML is never modified.

| Profile | Selection | Effect | Fail-closed rule |
| --- | --- | --- | --- |
| `narrow_passage` | `costmap_profile:=narrow_passage` or `HSMIBOT_COSTMAP_PROFILE=narrow_passage` | both costmaps: `inflation_radius` 0.25, `cost_scaling_factor` 6.0 | unknown name aborts the launch |
| `speed_0_30` | `speed_profile:=speed_0_30` or `HSMIBOT_SPEED_PROFILE=speed_0_30` | DWB `max_vel_x` = `max_speed_xy` = 0.30 via `controller_params_file` | aborts with `HSMIBOT_SPEED_PROFILE_REJECTED` unless `HSMIBOT_MAX_LINEAR_SPEED` is set in the launch environment to a value in [0.30, 0.5]; setting only the bridge limit never selects it |

`hsmibot_full.launch.py` starts Nav2 and the motor bridge from the same environment, so the speed check sees
the bridge's own `HSMIBOT_MAX_LINEAR_SPEED`. If Nav2 is launched separately, the bridge (and NavigationGate) still
clamp to their own value, so the physical ceiling can only be lower than DWB, never higher. Even with both set,
Mission speed stays ≤ 0.20 m/s while the MQTT `max_speed` cap is 0.20 (section 1). The Gateway Teleop limit is a
third, separate copy of `HSMIBOT_MAX_LINEAR_SPEED` in the Gateway container.

## 5. Not done / required before use

- No live Nav2, costmap visualisation, doorway trial or braking-distance measurement was performed.
- The `base_footprint` → physical body offset and the LiDAR mount must be measured (section 2).
- Default speed limits, footprint, collision polygons, watchdog, leases and NavigationGate are unchanged.
