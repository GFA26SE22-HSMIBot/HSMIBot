# FULL Nav2 LiDAR Collision Monitor

Offline integration record for ROS 2 Humble. This change does not claim a measured
10 cm clearance and does not authorize powered motion. Global/local costmaps and
their 0.28 m inflation remain unchanged; route clearance still needs measurement
and planner/costmap tuning when required.

## Production chain and fail-closed boundary

```text
controller_server + behavior_server -> /full/cmd_vel_nav
velocity_smoother                  -> /full/cmd_vel_smoothed
collision_monitor                  -> /full/cmd_vel_safe
minimal_motor_bridge               -> /full/set_motor
RRC watchdog                       -> motor serial
```

`minimal_motor_bridge` has no subscription to `/full/cmd_vel_smoothed`. It accepts
Twist only from `/full/cmd_vel_safe`, and both bridge and Gateway require this exact
graph:

- one `velocity_smoother` publisher and one `collision_monitor` subscriber on
  `/full/cmd_vel_smoothed`;
- one `collision_monitor` publisher and one motor-bridge subscriber on
  `/full/cmd_vel_safe`;
- no duplicate publisher or subscriber on either topic.

The bridge also requires `hsmibot_sllidar` as the only `/scan_raw` publisher, a valid `/scan_raw` received within 0.35 s, a scan header
stamp within 0.35 s of ROS time, the LiDAR-to-`base_footprint` transform at that
stamp, and a current `odom`-to-`base_footprint` transform. A stale/malformed scan,
missing TF, monitor disappearance, ownership change, or safe-command timeout
disarms immediately. If an execution was armed, the fault latches; restoring or
restarting only the monitor cannot resume that execution.

This extra bridge guard is required on Humble: upstream Collision Monitor's source
path returns no collision points when the scan is stale or cannot be transformed,
so `source_timeout` by itself is not a fail-closed motor boundary.

## Zones

The physical footprint is 0.30 x 0.25 m, represented by half extents x=0.15 m and
y=0.125 m. Static rectangles surround all four sides, so the same protection is
applied to forward, reverse, lateral mecanum motion and rotation.

| Zone | Polygon half extents | Distance beyond footprint edge | Action |
| --- | --- | --- | --- |
| slowdown | x=0.48 m, y=0.455 m | 0.33 m | multiply x/y/yaw by 0.4 |
| stop | x=0.35 m, y=0.325 m | 0.20 m | output zero |

At the configured 0.20 m/s cap, slowdown limits linear speed to 0.08 m/s. The stop
boundary is deliberately not 0.10 m: its additional 0.10 m is an unverified design
reserve for 6.8 Hz scan sampling, processing, command propagation and physical
braking. Actual braking distance, LiDAR blind regions, obstacle reflectivity and
floor conditions must be measured with motor power controlled before claiming a
10 cm minimum.

Humble uses `max_points`; action triggers when points inside a polygon are greater
than `max_points`. Both zones use `max_points: 0` (one valid point triggers). Do not
replace this with the newer `min_points` name on the pinned Humble installation.

## Build and offline tests

On the Pi, inside the retained ROS workspace/container, building does not launch
ROS or touch the motor:

```bash
source /opt/ros/humble/setup.bash
cd /home/ubuntu/ros2_ws
colcon build --packages-select controller navigation hsmibot_gazebo --symlink-install
```

Repository-host offline checks:

```bash
PYTHONPATH=ops:ops/tests python3 -B -m unittest \
  test_full_navigation_launch test_nav2_component_loading test_nav2_humble_launch -v

PYTHONPATH=ros2_ws/src/robot_mqtt_gateway:ros2_ws/src/robot_agent:\
ros2_ws/src/robot_mqtt_gateway/test:ros2_ws/src/driver/controller:\
ros2_ws/src/driver/ros_robot_controller \
python3 -B -m unittest test_full_ros_and_transport -v
```

Use the Humble environment for `ops/tests/test_nav2_humble_launch.py`; it converts
the real component descriptions but doubles DDS, services and processes.

Mac offline result on 2026-11-04: 89 focused tests passed (37 launch/component,
27 Gateway/ownership/scan-safety, 7 simulator/mecanum and 18 FULL/stationary
non-regression), with zero focused failures. Shell syntax, Python compilation,
package XML and `git diff --check` passed. The Gateway-focused run used a test-only
inert `jsonschema` import stub because that Mac interpreter lacked the package;
schema behavior was not under test and no schema test result is claimed. No colcon
build was run on this Mac because the installed Pi/Humble package environment was
not available. A broad 291-test operations run found only existing environment/
fixture failures (old classroom-map expectations and macOS inspection/O_PATH
doubles); none were Collision Monitor tests.

## No-motor inspection on Pi (operator-run; not executed here)

Keep wheel power physically disconnected. Do not start Gateway or RRC. Start the
already approved stationary sensor graph, FULL Nav2 and the standalone bridge only.
With no Gateway lease and no RRC subscriber, the bridge stays DISARMED and
`graph_ready=false`; this is expected. Do not publish Twist or goals manually.

Read-only inspection:

```bash
ros2 lifecycle get /collision_monitor
ros2 topic info /scan_raw --verbose
ros2 topic info /full/cmd_vel_smoothed --verbose
ros2 topic info /full/cmd_vel_safe --verbose
ros2 topic info /full/set_motor --verbose
ros2 topic echo /full/motor_status --once
```

Required ownership:

```text
/full/cmd_vel_smoothed: publisher velocity_smoother; subscriber collision_monitor
/full/cmd_vel_safe:     publisher collision_monitor; subscriber minimal_motor_bridge
/full/set_motor:        publisher minimal_motor_bridge; zero subscribers (RRC absent)
```

Any extra endpoint is a failure, not a reason to weaken the ownership checks. Test
stop/slowdown with Gazebo or a separately approved isolated replay harness first.
For eventual powered validation, use only Backend-authorized Missions, measure the
path and physical stop distance, test all XY/yaw directions, stale scan, TF loss and
monitor/container termination, and retain results without changing MQTT contracts.

## Rollback rule

Rollback is whole-chain and only while FULL is stopped/disarmed: launch/config,
Gateway ownership checks, real bridge, simulator bridge and tests must return to
one matching revision before rebuilding. Never roll back only the monitor/launch
while leaving an old bridge that subscribes to `/full/cmd_vel_smoothed`. With the
new bridge, loss of Collision Monitor is deliberately fail-closed (no sole safe
publisher, `graph_ready=false`, active execution fault-latched); focused tests cover
missing/duplicate monitor and safe publisher. Default/MINIMAL launch never creates
Collision Monitor and retains its existing `cmd_vel` remap.
