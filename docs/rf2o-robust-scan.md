# RF2O robust scan processing — 2026-11-04

Scope: Robot source only. No Docker/ROS/hardware startup, live movement, map change or deployment was performed.
Mac baseline: main `572f80f`, initially clean. The supplied `/tmp/hsmibot-pi-20261104` node differs only by
the verified covariance block; that block is preserved verbatim. The supplied stationary launch is identical.
Pi active-map/START/start_pose.py refer to `map_apartment_20261104`; Mac has the older map configuration.
Those navigation files, the apartment map and the Pi snapshot are unchanged. The operator confirmed that
RF2O core/header/CMake have no other uncommitted Pi edits. Applying the patch still requires a clean check
against the actual Pi HEAD; no whole-repository replacement is part of this change.

## Files in this change

Under `ros2_ws/src/rf2o_laser_odometry/`: `src/CLaserOdometry2DNode.cpp`,
`src/CLaserOdometry2D.cpp`, both corresponding headers, `src/ScanPreprocessor.cpp`,
`include/rf2o_laser_odometry/ScanPreprocessor.hpp`, `CMakeLists.txt`, `package.xml`,
and `test/test_rf2o.cpp`. Outside the package: `ops/robot_ops/rf2o_drift.py`,
`ops/tests/test_rf2o_drift.py`, and this document (12 files total).

## Algorithm and failure semantics

- Normalize by `angle_min + i*angle_increment`, not array index. Default output is 1080 distinct directions
  on `[-pi, pi)`. A clockwise source is supported. Initialization uses this same normalized geometry.
- Linear interpolation requires two adjacent valid rays, an angular gap <=0.01 rad and a range difference
  <=0.05 m. At a depth discontinuity use the nearest ray; invalid/unknown angular coverage remains zero
  (RF2O's invalid sentinel). No interpolation over invalid rays or large gaps.
- Sanitize NaN/Inf/zero/out-of-range returns. A local median is applied only across a connected three-ray
  surface (spread <=3 cm). Only isolated far spikes >10 cm above consistent neighbours are discarded;
  short foreground returns survive, including isolated near returns falling between output bins. This is
  an internal copy, never a replacement `/scan_raw` publication.
- Reject inconsistent geometry, fewer than 70% valid output rays, empty/changing frame, stale/future stamps,
  duplicate/reversed stamps and implausibly short intervals. Gaps >0.5 s require a new reference at the last
  known pose and a warning: intervening motion is unobserved. The reseed itself publishes no odometry.
- RF2O pyramids keep the actual angle increment at every decimation level. Smoothing is symmetric on
  valid connected surfaces; missing neighbours no longer move the filter's angular centre. Depth edges
  are excluded from range-flow constraints, but are retained in the scan.
- A keyframe supplies a fixed scan/pose reference. Every accepted scan estimates a fresh relative pose;
  the reference advances after 2 cm or 0.01 rad. Thresholds control re-anchoring, not a pose/velocity deadband.
  Slow motion below those thresholds is still published. Nothing depends on `/cmd_vel` or motor state.
- Guard zero derivative weights, use a finite residual-based Cauchy scale (3 mm range-noise floor), check
  observability/finite solutions and use atan2 for small rotations. Velocity uses consecutive output poses
  and real scan timestamps, even while the scan reference remains fixed.
- Core failure returns false. The wrapper does not publish odometry/TF, warns and reseeds on the next
  accepted scan. It never turns bad data into a fresh zero-motion success. Covariance remains the Pi values:
  pose X/Y=0.0025, yaw=0.01; twist VX=0.01, WZ=0.04.

## Startup parameters

| Parameter | Default | Meaning |
|---|---:|---|
| normalized_beams | 1080 | Fixed grid; allowed 64..4096 |
| normalized_angle_min / normalized_angle_span | -pi / 2pi | Start and angular coverage; full revolution is half-open |
| max_interpolation_gap | 0.01 rad | Largest adjacent source-ray gap to interpolate |
| max_interpolation_range_jump | 0.05 m | Preserve depth edges |
| median_filter_enabled | true | Connected-surface three-ray median |
| median_max_range_jump | 0.03 m | Surface spread for median / consistent spike neighbours |
| outlier_range_jump | 0.10 m | Isolated far-return rejection |
| min_valid_ratio | 0.70 | Minimum normalized coverage |
| max_scan_age / max_future_offset | 0.50 / 0.10 s | Relative to the node ROS clock |
| min_scan_interval / max_scan_gap | 0.02 / 0.50 s | Reject bad timing / reseed after gaps |
| use_keyframes | true | Fixed-reference estimation between re-anchors |
| keyframe_translation / keyframe_rotation | 0.02 m / 0.01 rad | Re-anchor thresholds, not motion clamps |

Parameters are read at startup. No stationary launch change is required: node defaults apply.
Preprocessing is O(input rays + grid rays), two input-sized scratch vectors plus one output vector
(about 13 KiB at 1130/1080 rays). There is no additional-frame buffering or waiting. The existing wrapper
loop remains 10 Hz. Actual end-to-end latency and CPU budget on Pi 5 are not yet measured.

## Selective synchronization and rollback (operator-run later)

The delivery patch is generated against the supplied Pi covariance node and Mac HEAD for other existing
RF2O files. It intentionally does not re-add/undo covariance. It includes only the RF2O package, this note
and the read-only observer/tests. Transfer the patch to Pi after review; do not copy the whole repository.

From the Pi repository, first preserve its RF2O package and inspect the patch:

```sh
tar -czf /tmp/rf2o-before-robust-20261104.tgz ros2_ws/src/rf2o_laser_odometry
git apply --stat /tmp/hsmibot-rf2o-robust-20261104.patch
git apply --check /tmp/hsmibot-rf2o-robust-20261104.patch
git apply /tmp/hsmibot-rf2o-robust-20261104.patch
git diff --check
```

If the check conflicts, merge only the indicated hunks and retain Pi edits; do not force a replacement.
Rollback source with `git apply --reverse --check` then `git apply --reverse` on this same patch only
while those hunks are unchanged. This restores the covariance baseline, not the pre-covariance node.
If later edits conflict, use the RF2O backup for a selective merge; never reset the whole worktree.

## Build/test in an already-running retained Docker container (not executed here)

This uses a separate overlay, keeping the existing install usable for rollback. No service is started.

```sh
docker exec -u ubuntu -w /home/ubuntu/ros2_ws gfa26se22-hsmibot-ros bash -lc '
  source /opt/ros/humble/setup.bash &&
  colcon --log-base /tmp/rf2o-robust-log build --packages-select rf2o_laser_odometry \
    --build-base /tmp/rf2o-robust-build --install-base /tmp/rf2o-robust-install \
    --cmake-args -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=RelWithDebInfo &&
  ctest --test-dir /tmp/rf2o-robust-build/rf2o_laser_odometry --output-on-failure -V'
```

The existing launch explicitly sources its original workspace install. Activating the new overlay therefore
needs a separately controlled runtime procedure; successful compilation does not switch the running binary.
Runtime rollback selects the retained original install/binary after stopping only the owned test process.
No map, START, Nav2 configuration, Gateway, EKF or motor bridge is part of either operation.

## Ten-minute read-only drift observation (not executed here)

With the robot physically stationary and the intended stack already running, run from the host repository:

```sh
docker exec -i -u ubuntu -w /home/ubuntu/ros2_ws gfa26se22-hsmibot-ros bash -lc \
  'source /opt/ros/humble/setup.bash && source install/setup.bash && python3 - --duration 600' \
  < ops/robot_ops/rf2o_drift.py > /tmp/rf2o-before.json
```

Repeat as `/tmp/rf2o-after.json` only after an approved rollout. The observer subscribes to `/scan_raw`,
`/odom_rf2o`, `/odom`, `/amcl_pose`; it creates no application publishers, command clients or launch processes.
Standard rclpy parameter-event/discovery metadata endpoints may still exist.
It reports final/max translation and wrapped yaw relative to the first valid pose, sample counts, data span,
rejected stamps and valid-ray ratio. Missing/single-sample topics are unavailable. Exit 2 marks an interrupted
window or insufficient odom time coverage. Examine sample count/span as well as displacement: a silent or
failing estimator is not low drift. A stationary world with moving people is not equivalent to the synthetic tests.

## Local verification boundary

Real ROS Humble C++ headers/libraries (rclcpp 16.0.19, Eigen 3.4) were used on macOS. The algorithm test
constructs no ROS Node and never calls rclcpp::init: no DDS, runtime or hardware is needed.
The local rcutils export erroneously adds Linux `-latomic`, and message exports load Python generator
libraries without libpython. Temporary build-only link filtering and libpython preload were required on Mac;
no dependency or production CMake was changed to hide these host packaging issues. A native Linux ARM64
build and real 10-minute before/after acceptance remain pending.

Verified locally:

- Built both the real ROS wrapper executable and algorithm/tests in RelWithDebInfo and ASan+UBSan builds.
  The wrapper executable was never run. No sanitizer errors were reported by the offline solver tests.
- CTest: 1 executable, 10/10 internal groups, in each build: invalid metadata/timestamps/coverage;
  angular mapping/filter/gaps/foreground preservation; solver shape/NaN/observability guards;
  stationary variable beams; simulated vibration/noise; slow translation; translation; rotation;
  combined motion; stop/reverse. Counts alternate 1127/1130/1137 with varying angular metadata.
- Simulated 600 stationary scans (~88 s at 6.82 Hz), with bounded 0.5 mm / 0.0005 rad physical
  vibration, 2 mm range noise, ~0.3% far spikes and ~96.6% valid raw rays: maximum displacement
  0.000636 m and yaw 0.001379 rad (~0.079 degrees). This is not a Pi measurement.
- Synthetic translation up to 1 m: maximum position error 0.0266 m; pure rotation up to 0.2 rad:
  maximum yaw error 0.0148 rad. Slow motion is asserted before the re-anchor threshold.
  These bounds describe this fixture, not general navigation accuracy.
- Measured non-sanitized test loop including ray simulation, preprocessing and solver: roughly
  0.14..0.16 ms/frame on this Mac. Do not use that number as a Pi CPU/latency guarantee.
- Python offline tests: observer 2/2, stationary launch 2/2, port boundaries 5/5. The last suite first
  failed under system Python without PyYAML (`PYTHON_YAML_REQUIRED`), then passed under the existing
  ROS Python environment; no package installation or map modification was needed.
- `git diff --check`: clean. Covariance values match the supplied Pi patch.

Python test commands (from the repository; use an existing Python with PyYAML for port boundaries):

```sh
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=ops python3 -B -m unittest discover -s ops/tests -p test_rf2o_drift.py -v
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=ops python3 -B -m unittest discover -s ops/tests -p test_stationary_launch.py -v
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=ops python3 -B -m unittest discover -s ops/tests -p test_port_boundaries.py -v
```

For later real acceptance, keep the same stationary placement and observation duration. Compare max/final
drift and message coverage, not only a final pose that could return near its start. Also inspect rejection/reseed
warnings and output gaps. Ctrl-C stops just the observer; no estimator or hardware teardown is performed by
this script. Hardware motion acceptance remains a separately authorized operator task.
