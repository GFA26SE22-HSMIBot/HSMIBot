# HSMIBot boot-time FULL bring-up

Power on → the robot starts everything and waits, stationary, for Backend Missions:

| Piece | How it starts | On failure |
| --- | --- | --- |
| ROS container, device aliases, `hsmibot_full.launch.py` (sensors, camera + Vision Worker, Nav2 with AMCL seeded at START, RRC, motor bridge, effects agent) | `hsmibot-robot.service` (systemd, enabled) | RRC/bridge exit → whole launch stops → systemd restarts it (10 s, max 5 per 10 min) |
| FULL Gateway `hsmibot-full-gateway`, telemetry `hsmibot-robot-telemetry` | Docker `--restart unless-stopped` | Docker restarts them; they wait for the ROS graph |

Nothing in the bring-up moves the robot. Motion still requires a Backend Mission, a valid
`authority-full-review.json` window, the Backend's 50 ms lease, and connected motor power.
Enabling the service is the operator's approval to run the FULL stack unattended.

Commands (after install): `robot-up`, `robot-down` (Gateway first, then the ROS stack; stays down until
`robot-up` or the next boot), `robot-status` (read-only, exit 0 only when every row is `OK`).

## Install on the Pi (once)

```bash
cd /home/hsmibot/GFA26SE22-HSMIBot
sudo ops/bringup/install.sh --user hsmibot          # unit + /usr/local/bin/robot-*; writes /etc/hsmibot-full/bringup.env
# v2 configs (no secrets in git): /etc/hsmibot-full/{gateway.full.json,authority-full-review.json,fastdds-udp-only.xml,robot-password}
#                                 /etc/hsmibot-telemetry/{telemetry.json,password}
ops/bringup/hsmibot-containers.sh create            # Gateway + telemetry, restart unless-stopped, v2 journal
robot-up && sleep 45 && robot-status
```

Remove the legacy autostart of anything else that publishes motor commands before enabling this.

## Measure the START pose (once per map)

1. Mark START on the floor; place the robot there facing the demo direction. Motor power **off**.
2. With no `ros2_ws/src/navigation/config/start-pose.json`, `robot-up` logs `HSMIBOT_START_POSE_UNCONFIGURED`
   and AMCL waits. In RViz use **2D Pose Estimate** (publishes `/initialpose`; "2D Goal Pose" is disabled),
   then refine without moving: `ros2 service call /request_nomotion_update std_srvs/srv/Empty` (repeat ~10×)
   until the scan overlays the map.
3. Read the pose: `ros2 run tf2_ros tf2_echo map base_footprint` (translation x/y, RPY yaw in radians).
4. Copy `start-pose.json.example` to `start-pose.json` with those values (the launch verifies the map name,
   finite values, |yaw| ≤ π and that the point lies inside the map image) and commit it.
5. Create the same point on the Backend map so Missions and the web map share it:
   `POST /api/maps/{mapId}/endpoints` with
   `{"endpointKey":"START","name":"Điểm bắt đầu","endpointType":"PARK","frameId":"map","x":…,"y":…,"yaw":…}`.
6. `robot-down && robot-up`; `robot-status` must show `tf:map->base_footprint OK` near START, and the
   Backend `/api/robots/{id}/status` pose must match.

Each demo: place the robot on the START mark before power-on. If it is moved by hand, set the pose again
in RViz (step 2) — AMCL is not re-seeded until the next bring-up.
