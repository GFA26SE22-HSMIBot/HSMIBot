# Navigation localization fix (workflow-agent)

This patch targets the bug observed on the real robot where AMCL can be aligned
with `2D Pose Estimate`, but after a Nav2 goal the robot/laser pose drifts and the
robot does not finish at the expected RViz goal.

## Root causes found in this branch

1. `controller/odom_publisher_node.py` publishes `/odom_raw` by integrating the
   commanded `cmd_vel`; it is not measured encoder odometry. The EKF was fusing
   `/odom_raw` as `vx`, `vy`, and `vyaw`, so commanded motion was being treated as
   sensor truth.
2. The EKF fused yaw pose from both RF2O and the complementary-filter IMU. The
   IMU filter is configured with `use_mag: False`, so its yaw is gyro-integrated
   and can drift. The patch keeps RF2O yaw pose and uses only IMU yaw rate.
3. Nav2 DWB/velocity smoother were configured for up to `0.4 m/s` and `1.0 rad/s`,
   while `app_cmd_vel_callback()` clamps Nav2 `/cmd_vel` to `0.2 m/s` and
   `0.5 rad/s`. This mismatch makes DWB predict motion the robot cannot execute.
4. AMCL used `DifferentialMotionModel` although the chassis is mecanum, and its
   update thresholds were relatively coarse for the ~6-7 Hz lidar.
5. The command-integrated mecanum odometry ignored `linear_y` in pose integration
   and did not apply `angular_correction_factor`.
6. Navigation defaulted to TEB although TEB is not installed in the current stack.

## Changes

- EKF no longer fuses command-derived `/odom_raw`.
- RF2O becomes EKF `odom0`: x, y, yaw, and measured forward velocity.
- IMU contributes yaw angular velocity only.
- Correct mecanum open-loop x/y integration and angular correction.
- AMCL uses `nav2_amcl::OmniMotionModel`.
- AMCL updates after ~5 cm / ~0.05 rad and no longer assumes startup pose `(0,0,0)`.
- DWB and velocity smoother limits match the real controller (`0.2 m/s`, `0.5 rad/s`).
- Goal/movement thresholds are tightened for the classroom test.
- DWB is now the default instead of unavailable TEB.

## First hardware validation

After rebuilding and relaunching, set the initial pose manually in RViz. Do not
send a goal until the red laser scan matches the static map.

Verify:

```bash
ros2 param get /ekf_filter_node odom0
ros2 param get /ekf_filter_node odom0_config
ros2 param get /ekf_filter_node imu0_config
ros2 param get /amcl robot_model_type
ros2 param get /amcl update_min_d
ros2 param get /amcl update_min_a
```

Expected important values:

```text
odom0 = odom_rf2o
odom0_config = x,y,yaw,vx only
imu0_config = vyaw only
robot_model_type = nav2_amcl::OmniMotionModel
update_min_d = 0.05
update_min_a = 0.05
```

Then teleop a short straight movement and a ~30-45 degree in-place turn. Confirm
that the laser remains aligned with the static map. Only then test a Nav2 goal
0.5-0.8 m away in clear space.
