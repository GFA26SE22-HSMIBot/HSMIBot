# M5 discovery, implementation and deployment

M5 implementation baseline `2cc2835`, branch feat/robot-gateway-map-zone; finalized
as `0115b28`, now integrated in `5813f4e`. The discovery table below retains the
initial source/runtime snapshot. Later isolated saved-map checks and separate
stress reports are recorded in [test evidence](test-evidence.md); they do not prove
active physical pose/path sources. Read [navigation/map limitations](navigation-map-limitations.md)
for unresolved gray-205 semantics, visually accepted draft boundary, prohibited
external targets and the absence of deployed geofence enforcement. Source and safe read-only
ROS graph inspection on 2026-10-16. Exactly one physical robot; no real navigation,
SLAM, camera, motor, localization reset or active map/zone write was performed.

## Verified sources versus runtime availability

| Finding | Evidence / boundary |
|---|---|
| Occupancy source /map | navigation RViz configuration declares Map /map with transient-local QoS; navigation.launch.py delegates to Nav2 bringup with map YAML; SLAM launch/config declares map frame |
| Planned source /plan | navigation/rviz/navigation.rviz Path topic /plan; Nav2 config uses nav2_navfn_planner/NavfnPlanner |
| TF frames | Nav2 AMCL/bt/costmap configs: map, odom, base_footprint; slam/config/slam.yaml matches; Agent current-zone lookup map frame -> base_footprint |
| Providers | Nav2 map_server/AMCL configuration or slam_toolbox; actual active provider not verified by live graph |
| Odometry | controller/odom_publisher_node.py publishes odom_raw; EKF config consumes odom_rf2o + imu; navigation uses /odom. No odom subscription/fallback added |
| Semantic map | robot_agent/config/world_model.json: map_classroom_2, local-fixture-v1, frame map, status ACTIVE |
| Persisted raster | slam/maps/map_classroom_2.yaml: resolution .05, origin [-7.89,-11.9,0], trinary PGM. Several other YAML/PGM maps exist |
| Identity mismatch risk | Navigation launch default map_01 differs from semantic map_classroom_2. Runtime launch arguments/active raster are NOT established; explicit map_id binding required |
| World Model | Agent loads JSON into read-only WorldModelStore/ZoneManager; zones/endpoints YAML are earlier formats, not the export source used here |
| Zones/endpoints | JSON zone boundary_data x/y + restrictions/priority; endpoints position_x/y/orientation/tolerance; endpoint_groups members endpoint_id/sequence_no/required |
| Current zone | Existing Agent publishes map_id, nullable zone_id/name, x/y from TF; no source timestamp/frame/yaw added to that frozen topic |
| Runtime graph | `ros2 topic list -t --no-daemon` returned only /parameter_events and /rosout. No live map, TF or path publication was verified; configurable adapters and isolated synthetic sources used instead |

Read-only inspection command inside existing container sourced Humble, used a
12-second timeout and did not start a ROS daemon or production service. Existing
temporary development interpreter had nav_msgs, geometry_msgs, tf2_ros, websockets
and jsonschema available; no package installation/image change was required.

## Implemented architecture

```text
existing GatewayNode / RealtimeBridge / one authenticated WSS session
  optional MapRosBridge: /map + /plan + TF listener, zero-timeout lookup timer
  -> latest grid/path slots -> ONE map worker -> maps.sqlite3
  -> latest pose/localization/path/trail slots (bounded)
  -> explicit BE map_zone_v1 opt-in
  -> lower-priority metadata/chunks/final ACK channel + ephemeral telemetry
  <- staged catalog proposals -> maps.sqlite3 decision -> correlated status

existing M4 inbox/outbox/command bridge + Media v1 pipeline stay independent
```

No extra StepResult/current_zone subscriber, no second Gateway node/socket, no map
or command publisher. TF Buffer/listener runs on existing executor, cache 5 s,
no spin thread. Map compression/hash/catalog validation/persistence runs in one
additional bounded worker. Stage work uses four slots; grid/path use one replaceable
message each. ROS callbacks do bounded admission checks and retain message references;
they do not compress grids, read files or wait for SQLite/network/TF.

M4 heartbeat/reliable event work is serviced before M5. An outstanding M4 reliable
event prevents M5 sends; draining is rechecked through the existing journal poll.
Bulk frames <=8192 compressed bytes (base64 <=10924 chars), one in flight, at most
three sends before pausing transfer. Telemetry never enters durable M4 outbox.
Network socket backpressure is shared; an already-started bounded frame cannot be
preempted and still uses the existing send timeout. This is scheduling priority,
not a hard real-time latency guarantee. Media's existing disk callback can still
delay the shared executor. Production resource coexistence remains unverified.

## Configuration and state

Existing gateway.yaml documents all additive defaults. map_telemetry_enabled=false,
catalog_sync_enabled=false; realtime/commands/uploads retain previous defaults.
To deploy later, confirm provider/topics/QoS/frames, explicit map_id, actual active
World Model path, BE extension support, state persistence, resource budget and approval.
No hostname, secret or active map is configured by this milestone.

ROS runtime dependencies added to Gateway manifest: nav_msgs, geometry_msgs,
tf2_ros_py. Imports are lazy behind M5 enablement. Existing Python WSS pins remain
unchanged. No new pip dependency, Docker modification or service restart is required
by this implementation. Colcon build/test uses an existing dev interpreter and /tmp.

Defaults: 1,048,576 cells (hard configurable cap 4,194,304), one hash/compress batch
per >=5 s; 4096 input path poses, <=128 output poses; 2 Hz pose timer, TF max age
2 s, path age 5 s; trail <=128 points/60 s/.05 m displacement; bulk interval 1 s.
Path limit hard caps: input 8192/output 128; pose rate hard cap 2 Hz. World Model
source <=32768 UTF-8 bytes and global JSON complexity bounds. Never read media/camera
data to implement maps. Invalid/oversized sources emit diagnostics, not guessed data.

State files maps.sqlite3[-wal/-shm] live beside unchanged queue.sqlite3 and
realtime.sqlite3 in private persistent state_dir. WAL/FULL, immediate transactions,
private no-follow paths, initial fsync and map/robot/frame identity pin protect state.
One snapshot +128 proposal decisions, main DB max 4096 SQLite pages (normally
16 MiB), checkpointed WAL; this is not a hard total filesystem quota. Low free space
prevents new writes. M5 errors remain isolated from M4; inspect realtime health.maps
worker_alive/negotiated/code/rejected. No automatic pruning/deletion of decisions.

Peak memory includes the current ROS grid, one queued grid, packing/compression
buffers, compressed cache and bounded SQLite/TF/telemetry buffers. At maximum cells
this is several times grid size; initial Gate C did not measure on-robot CPU/RSS.
The separate synthetic stress summary is not production resource/coexistence
certification; retain its original report for measured values. A
noisy maximum map can take minutes to transfer at the default bulk interval; tune
only after resource measurement. Intermediate map revisions can coalesce. Static
identical grids preserve version and observation metadata and are not resent.

## Recovery and limitations

Restart loads a checksum-checked cached snapshot, preserving original observation
time and transfer IDs. It is a historical cache until a new grid arrives; pose
stays unavailable. Map hash change resets trail/path association; TF gap/time rollback
cannot draw a false motion segment. Missing/rejected sources remain explicit.
BE disconnect does not stop a robot step or change active map/zone configuration.

Catalog is read once; no hot-reload or existing staging API was found/wrapped.
All accepted proposals remain STAGED_NOT_ACTIVE. Actual activation, Nav2 map load,
AMCL reset, restriction changes, file writes and service restart are BLOCKED pending
separate approval/design. BE owns long-term storage and future activation state;
current Agent behavior remains local/frozen. No visualization implies safety policy.

M5 tests demonstrate conversion, mock WSS and synthetic ROS interoperability only.
They do not establish actual TF freshness, live /plan QoS, active-map identity,
statistical localization quality, navigation safety, real BE persistence, browser
dashboard success or HARDWARE E2E PASS. See test-evidence.md and open-issues.md.
