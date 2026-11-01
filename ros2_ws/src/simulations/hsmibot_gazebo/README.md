# HSMIBot Gazebo Fortress (Phase 2)

Simulation is a **separate execution mode**. It does not replace REAL_ROBOT
bring-up. `HSMIBOT_EXECUTION_MODE=simulation` is set only by these launch files.

The official Nav2 map stays `map_classroom_3_20261023.yaml`. `worlds/classroom.sdf`
is a physical extrusion of that occupancy grid (same origin `-1.27,-1.32` and
`0.05 m` cells). Do not load the PGM into Gazebo as a heightmap.

## Contracts kept from Phase 1

- LiDAR on ROS: `/scan_raw` (BEST_EFFORT once bridged)
- Odometry: `/odom`, TF `odom → base_footprint` from Gazebo only (no EKF here)
- IMU: `/ros_robot_controller/imu_raw`
- Camera: `/aurora/rgb/image_raw`
- Clock: `/clock`, `use_sim_time:=true`
- No Agent `/cmd_vel`. Teleop for this phase is `/cmd_vel_sim`
- FULL motors in sim: `sim_motor_bridge` + `sim_rrc` (never `ros_robot_controller`)

## Terminal tests (no Backend, no Frontend)

```bash
cd ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select hsmibot_gazebo
source install/setup.bash
ros2 launch hsmibot_gazebo hsmibot_gz.launch.py
```

In another terminal:

```bash
ros2 topic echo /clock --once
ros2 topic echo /scan_raw --once
ros2 topic echo /odom --once
ros2 run tf2_ros tf2_echo odom base_footprint
ros2 topic pub /cmd_vel_sim geometry_msgs/msg/Twist "{linear: {x: 0.1}}" --once   # forward
ros2 topic pub /cmd_vel_sim geometry_msgs/msg/Twist "{linear: {x: -0.1}}" --once  # back
ros2 topic pub /cmd_vel_sim geometry_msgs/msg/Twist "{linear: {y: 0.1}}" --once   # left
ros2 topic pub /cmd_vel_sim geometry_msgs/msg/Twist "{linear: {y: -0.1}}" --once  # right
ros2 topic pub /cmd_vel_sim geometry_msgs/msg/Twist "{angular: {z: 0.3}}" --once  # rotate
```

Optional Nav2 overlay (still no MQTT Gateway):

```bash
ros2 launch hsmibot_gazebo hsmibot_gz_nav2.launch.py
```

That launch uses `/full/navigate_to_pose` and `use_sim_time:=true`. FULL Gateway
admission still needs localization confirmation; it is not auto-true.

Regenerate the world after a map change:

```bash
python3 -m hsmibot_gazebo.occupancy_world
```

## Phase 4: Backend Mission on the VPS broker

SIM reuses MQTT v2 (`hsmibot/v2/robots/hsmibot/...`) and client `hsmibot-robot`.
Stop the Pi FULL Gateway first. Copy `ops/mqtt/gateway.full.json.example` to a
mode-600 file (`enabled: true`, real CA/password/authority ≤24h). Do not commit
those files.

```bash
export HSMIBOT_FULL_CONFIG=/path/to/gateway.full.json
# optional: export HSMIBOT_TELEMETRY_CONFIG=/path/to/telemetry.json
ops/sim/hsmibot-sim.sh check
ops/sim/hsmibot-sim.sh start
ops/sim/hsmibot-sim.sh status
ops/sim/hsmibot-sim.sh stop
```

`start` refuses to run when a previous simulation process is still alive.
`stop` signals that session, then the sim-owned processes only, and exits 2
if any remain. `status` prints `processes: CLEAN` or `processes: DIRTY`.
Headless Gazebo is the default (`HSMIBOT_GZ_HEADLESS=1`).

Wait for `graph_ready=True localization_ready=True mqtt_ready=True`. Then start a
Mission from Backend (WAIT `duration_seconds=1`). `HSMIBOT_SIM_MQTT_LOOPBACK=1`
is offline only and must not be set with the VPS broker. Do not set
`HSMIBOT_FULL_LIVE_APPROVED` on the laptop.
