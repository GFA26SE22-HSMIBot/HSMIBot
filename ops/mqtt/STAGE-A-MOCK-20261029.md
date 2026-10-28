# Mock Stage A on the real Pi — 2026-10-29

Motor power physically disconnected (operator-confirmed). Robot **not** on the registered map:
AMCL used a mock initial pose (1.705, 0.505, yaw 0) chosen automatically as a free cell with 0.45 m
clearance in `map_classroom_3_20261023`. This validates the Backend → MQTT → Gateway → Nav2 → result
chain and stop paths; it is **not** a Stage A PASS for localization and grants nothing for Stage B.

## Components

Sensors: `hsmibot_stationary.launch.py lidar:=true camera:=false vision:=false` in domain 0
(static TF, sllidar ~6.8 Hz, RF2O, EKF). Nav2: registered-map launch `full_navigation:=true`,
`NAV2_COMPONENTS_LOADED 11/11`, caps `max_vel_x=0.1`, `max_speed_xy=0.1`, smoother
`[0.1,0.0,0.5]/[-0.1,0.0,-0.5]`. RRC (`full_navigation_only`, `/dev/rrc` alias as in
`start_hsmibot.sh`), bridge, Gateway container `hsmibot-full-gateway` (image `full01e-local`, uid 10001,
flat file mounts, retained C8 journal), Backend `5a5cbed` with navigation authority.

## Results (runs 8–13, fresh IDs; Backend API and Robot journal agree, all ACKED)

| Case | Run | Result | Observation |
| --- | --- | --- | --- |
| Goal = current pose, timeout 30 | 8 | SUCCEEDED | Nav2 "Reached the goal", 0.45 s after dispatch |
| Cancel before dispatch (probe subscriber broke admission) | 9 | CANCELED / CANCELED_BY_BACKEND | tombstone path; motors 0 |
| Cancel in flight, 0.4 m goal | 10 | CANCELED / CANCELED_BY_BACKEND | Nav2 goal canceled < 0.3 s after Backend cancel; owner not faulted |
| Timeout 3 s (before fix) | 11 | FAILED / ROS_GRAPH_ISOLATION_LOST | mislabeled, see fix 3 |
| Timeout 3 s (after fix) | 12 | FAILED / NAVIGATION_EXECUTION_TIMEOUT | lease armed 3.0 s then revoked; owner faulted (by design) |
| Backend SIGTERM mid-run | 13 | FAILED / BACKEND_EXECUTION_LEASE_LOST | lease revoked, Nav2 canceled; result retried 8×, ACKed after Backend restart |

## Defects found live and fixed

1. `aed2f27`: two `LoadComposableNodes` chains raced; one bounded loader now loads 11/11 in ~1 s.
2. `b4ccf66`: Humble does not apply an action base-name remap to hidden `_action/*` endpoints, so
   bt_navigator served `/navigate_to_pose` and FULL had no server. Hidden endpoints are now remapped and
   `goal_pose` goes to `/full/disabled_goal_pose` (RViz "2D Goal Pose" can no longer start Nav2).
   Humble's behavior_server has one `cmd_vel` publisher per plugin; admission checks node identity.
3. `46a9707`: a Nav2 failure latched the execution fault one tick before its result, relabeling every
   real failure as `ROS_GRAPH_ISOLATION_LOST`. In-flight fencing now uses graph checks only.

## Operational notes

- The prepared `hsmibot-full-navigation-gateway` container cannot start: it nests file mounts inside a
  read-only directory mount. Use flat file mounts (`hsmibot-full-gateway`).
- Any extra subscriber on `/full/set_motor` (e.g. `ros2 topic echo`) correctly blocks admission; observe
  `/full/motor_status` instead. DDS keeps the stale endpoint for a few seconds after the probe exits.
- A `nohup … &` launch inside a non-interactive shell ignores SIGINT; stop it (and its
  `component_container_isolated` child) with SIGTERM after verifying the cmdline.
- Telemetry `pose` stays null while stationary: AMCL publishes `/amcl_pose` only on update.
  Follow-up: derive pose from TF `map → base_footprint`.

## Before Stage B

Robot on the registered map with a measured initial pose, measured footprint replacing
`robot_radius: 0.18`, verified RViz costmap outline, independent emergency cutoff operator, then a
short (0.3–0.5 m) clear target with motor power connected.
