# T04 — Costmap, footprint and velocity audit (2026-11-10)

Source audit only. No ROS, Nav2, motor or hardware run was performed; nothing here is evidence of safe
powered motion. Speeds, footprint and inflation defaults are unchanged and both profiles below are OFF
unless explicitly selected. The only edit to the shipped `nav2_params.yaml` is the Multi-Map UNKNOWN-space
hardening of section 6 (planner `allow_unknown: false`, explicit static-layer unknown handling).
Offline checks: `ops/tests/test_navigation_tuning.py`, `robot_mqtt_gateway/test/test_multimap.py`.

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
| DWB `FollowPath` | `max_vel_x` / `max_speed_xy` | 0.20 / 0.20 (`max_vel_y` 0) | `max_vel_theta` 0.65 | `nav2_controller_dwb.yaml` |
| DWB `FollowPath` floor | `min_speed_xy` / `min_speed_theta` | 0.05 | 0.2 | A sample is rejected only when under both (motor deadband, section 7) |
| behavior_server | `max_rotational_vel` | — | 0.65 | spin/backup recoveries |
| velocity_smoother | `max_velocity` / `min_velocity` | ±0.50 | ±0.50 | Mechanical ceiling, `max_accel` 2.5 / 3.2 |
| collision_monitor stop zone | `stop_zone` polygon | 0 inside | 0 inside | 0.015 m beyond each footprint edge (±0.165 × ±0.14 m), `max_points: 0` |
| collision_monitor slowdown zone | `slowdown_ratio` 0.4 | ×0.4 inside (0.08 at 0.20) | ×0.4 | **enabled**; 0.33 m beyond each edge (±0.48 × ±0.455 m) |
| Motor bridge clamp | `HSMIBOT_MAX_LINEAR_SPEED` | default 0.20, accepted [0.05, 0.5]; out of range aborts the bridge | — | Scales the planar (x, y) vector |
| NavigationGate | `max_linear_speed`, angular clamp | = bridge value (class default 0.2) | clamp ±0.5 | Lease 0.3 s, command timeout 0.25 s |
| Gateway Teleop | `validate_teleop` / `FullRos.teleop` | hard ceiling 0.5, then `full_protocol.max_linear_speed()` (`HSMIBOT_MAX_LINEAR_SPEED`, default 0.20; out of range = 0.0, i.e. Teleop refused) | 0.5 | `linear.y`, `angular.x/y` must be 0; the same value is reported in TELEMETRY `teleop` so the Web App bounds its sliders to it |
| MotorWatchdog | `timeout` 0.35 s, wheel value \|v\| ≤ 2.0 | — | — | Zeroes all four motors when commands stop |

**Effective limit today:** Missions 0.20 m/s linear (the minimum of the MQTT `max_speed`, DWB 0.20 and the bridge
0.20), usually 0.10 m/s because the Backend default is 0.10; 0.08 m/s inside the slowdown zone; 0 inside the stop
zone. Mission angular 0.65 rad/s everywhere (raised 30% from 0.5 for in-place turns; `full_protocol.NAV_MAX_ANGULAR_SPEED`
and the Backend's restricted angular limit follow it). Teleop 0.20 m/s / 0.5 rad/s.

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
- Current (both costmaps): `inflation_radius` 0.22 m, `cost_scaling_factor` 2.5. Cost decays as
  `252 · exp(−2.5 · (d − 0.125))` (Nav2 InflationLayer) from the inscribed radius to 0.22 m.
  Sized for small home maps (≥ robot circumscribed ~0.195 m and stop circumradius ~0.216 m). Soft
  costs bias Navfn toward open space so DWB is less likely to spin on wall-hugging paths.
- Lower bound: turning in place sweeps the collision monitor stop zone's circumscribed circle. With the former
  ±0.20 × ±0.175 m zone (0.266 m) and 0.22 m / 6.0 inflation, Mission 34 parked EP_PN2_02 ≈ 0.23 m from a wall; the
  final turn put the wall inside the stop zone, the collision monitor published one zero and then nothing, and
  NavigationGate latched `COMMAND_TIMEOUT` (restart required). The inflation radius must stay ≥ the stop-zone
  circumradius (asserted by `test_default_inflation_covers_the_collision_stop_zone`).
- 2026-11-13 (owner decision, more working space in a home): stop zone was ±0.17 × ±0.145 m (0.02 m beyond the
  footprint, circumradius 0.2234 m), inflation 0.225 m. On map `home_20261111_mvp` the cells ≥ the threshold from a
  wall/unknown rose from 30.0 % to 43.9 % of the free cells (5 cm grid).
- 2026-11-23 (small-map + people demo): inflation 0.22 m / scale 2.5, stop ±0.165 × ±0.14 m (0.015 m clearance),
  slowdown **enabled**, DWB `BaseObstacle` 0.5 / `PathDist` 24 / `RotateToGoal` 16, BT recovery order
  clear-local → **BackUp** → Spin(0.785) and no global costmap clear (keeps LiDAR people marks). Prefer open
  corridors via soft inflation costs; back up before spinning so a bad path does not dig in by rotating.
- Upper side: the previous 0.28 m / 4.0 inflated the whole width of a ~0.56 m opening, so the planner/DWB avoided or
  crept through it; 0.225 m leaves the middle ≈ 0.11 m of such an opening uninflated.
- Trial `narrow_passage`: `inflation_radius` 0.20 m, `cost_scaling_factor` 8.0. Still ≥ the circumscribed radius
  (so a rotating robot never enters lethal-adjacent space unnoticed) but decays faster, lowering the cost in
  0.45–0.5 m passages. It does not change the footprint, the lethal/inscribed cells, the collision monitor or any
  speed. Its benefit and its effect on wall clearance are unmeasured until tested on the robot. It is below the
  stop-zone circumradius (0.223 m), so a goal near a wall can trip the stop zone during the final turn.

## 4. Opt-in profiles (OFF by default)

Selected by `hsmibot_registered_map.launch.py` (used by `hsmibot_full.launch.py`): launch argument first, then
environment, else `default`. `default` passes the shipped files unchanged; a selected profile is written to a
private copy in `/tmp` (the same pattern as the START-pose seed) and the shipped YAML is never modified.

| Profile | Selection | Effect | Fail-closed rule |
| --- | --- | --- | --- |
| `narrow_passage` | `costmap_profile:=narrow_passage` or `HSMIBOT_COSTMAP_PROFILE=narrow_passage` | both costmaps: `inflation_radius` 0.20, `cost_scaling_factor` 8.0 | unknown name aborts the launch |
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

## 6. Map format and UNKNOWN space (Multi-Map, 2026-11-10)

**Saved map format** (what Nav2 Humble `map_saver` / `slam_toolbox` save and what the Gateway writes for a
Mapping Studio `SAVE_MAP`, `robot_mqtt_gateway/mapping.py` `to_pgm` + `map_yaml`):

- Image: binary PGM P5, 8-bit (`maxval 255`), **trinary** pixels only: `0` occupied, `254` free, `205` unknown.
  Image row 0 is the top (highest y); OccupancyGrid row 0 is the bottom, so rows are flipped on save and load.
- Save rule (map_saver trinary, thresholds ×100): cell `-1` → 205; `0..25` (≤ `free_thresh` 0.25) → 254;
  `≥ 65` (≥ `occupied_thresh` 0.65) → 0; anything in between → 205. The Gateway maps 101..127 (invalid
  OccupancyGrid values) to 0 (occupied), where map_saver writes 205: both are non-free.
- YAML: `image`, `mode: trinary`, `resolution` (m/cell), `origin: [x, y, yaw]` = the pose of the lower-left pixel
  (the bottom-left corner of OccupancyGrid cell (0, 0)) in the `map` frame, `negate: 0`, `occupied_thresh: 0.65`,
  `free_thresh`.
- Load rule (Nav2 Humble `map_io.cpp`): `occ = 1 − pixel/255` (negate 0); `occ > occupied_thresh` → 100,
  `occ < free_thresh` → 0, otherwise −1 (UNKNOWN; strict comparisons, equality is UNKNOWN).
- `free_thresh` default differs: Nav2 `map_saver` writes **0.25**, ROS 1 `map_server` wrote **0.196**. With 0.25 a
  205 pixel (`occ = 1 − 205/255 = 0.19608`) loads **FREE**; with 0.196 it loads **UNKNOWN**. Maps saved by Mapping
  Studio use `free_thresh: 0.196` (decision 2026-11-10), so unexplored space stays UNKNOWN after save → reload.
  The official `map_apartment_20261104.yaml` keeps `free_thresh: 0.25` and is not modified: its 1511 pixels of 205
  load FREE (0 UNKNOWN cells, 950 occupied, 6569 free in a 73 × 103 raster).
- **`free_thresh` is not a geofence.** It only decides how unexplored pixels load. Zones (`KEEP_OUT` etc.) are
  Backend metadata, not Nav2 costmap masks, and nothing here keeps the robot inside an area.

**Costmap / planner (`nav2_params.yaml`)**:

| Item | Setting | Effect |
| --- | --- | --- |
| global costmap | `track_unknown_space: true`, `trinary_costmap: true`, `unknown_cost_value: 255`, `lethal_cost_threshold: 100` (Humble defaults, now explicit) | static layer: map −1 → `NO_INFORMATION`, ≥ 100 → LETHAL, else FREE |
| planner `GridBased` (NavFn) | `allow_unknown: false` (was `true`) | `NO_INFORMATION` cells are treated as obstacles: no global path through UNKNOWN |
| local costmap | rolling window, `voxel_layer` + `inflation_layer` only | no static map layer; obstacles from `/scan_raw` |

Admission is independent of the costmap: every MOVE_TO_POINT goal and every PATROL_ZONE leg (at admission and
again before each leg starts) must be a FREE cell of the hash-verified registered map
(`configuration.target_permitted` → `start_pose.validate_map_point`, the same strict rule as Nav2), so goals on
UNKNOWN or OCCUPIED cells are refused (`FULL_ADMISSION_FAILED`), as is a START or initial pose (`POSE_NOT_FREE`).

Known limitation (Nav2 behaviour, not changed): the global `obstacle_layer` raytraces `/scan_raw` and combines with
`updateWithMax`, which lets a cell it currently observes as clear overwrite a static `NO_INFORMATION` cell with FREE.
So an unexplored area the LiDAR can see into (an open doorway) may become plannable while it is in view; goal
admission still refuses targets there. A keep-out costmap filter would be the next step if that matters.
Not verified on hardware: no costmap was visualised and no plan was computed on a real saved map.

## 7. Motor deadband and the FULL recovery tree (2026-11-13)

Mission 36 (EP_PN2_04 → EP_0012 on map 16) stood still and ended in a latched motor fault. Two causes:

1. **Deadband.** Odometry recorded during Missions 29–32 (`/evaluation` best sample vs `/odom`):

   | Commanded | Robot actually moved |
   | --- | --- |
   | turn in place 0.05–0.10 rad/s | 0–17 % of samples |
   | turn in place 0.10–0.15 rad/s | 0–67 % |
   | turn in place ≥ 0.20 rad/s | 82–100 % |
   | forward < 0.05 m/s | 6–14 % |
   | forward 0.05–0.075 m/s | 88 % |

   With `min_speed_xy`/`min_speed_theta` at 0, DWB mostly chose 0.02–0.1 rad/s turns while aligning, the wheels did
   not turn, and the progress checker (5 cm in 10 s) aborted FollowPath three times. Humble's
   `KinematicParameters::isValidSpeed` drops a sample only when |v_xy| < `min_speed_xy` **and** |ω| <
   `min_speed_theta`, so both are now set (0.05 m/s, 0.2 rad/s). A speed zone below 0.05 m/s cannot move the robot
   either way; with the floor DWB can then only turn in place there.

2. **Wait recovery.** Humble's default `navigate_to_pose_w_replanning_and_recovery.xml` cycles Clear → Spin →
   Wait 5 s → BackUp. Wait publishes nothing; the Velocity Smoother stops publishing `velocity_timeout` (1 s)
   after the last command and NavigationGate latched `COMMAND_TIMEOUT` 0.25 s later (observed 1.24 s after Wait
   began), which the Gateway reported as `ROS_GRAPH_ISOLATION_LOST`. In FULL mode `bt_navigator` now loads
   `config/navigate_to_pose_no_wait.xml` (the same tree without Wait). NavigationGate, the watchdog and the
   collision monitor are unchanged; a Collision Monitor stop still latches the same way (comment in
   `navigation_gate.py`).
