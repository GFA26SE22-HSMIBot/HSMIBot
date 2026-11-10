#!/usr/bin/env bash
# systemd ExecStop for hsmibot-robot.service. Stopping the `docker exec` client does not signal the
# launch inside the container, so signal it here: SIGINT, then SIGTERM, then SIGKILL, then leftovers.
set -uo pipefail
. "$(dirname "$(readlink -f "$0")")/common.sh"

inside() { docker exec "$ROS_CONTAINER" bash -c "$1"; }
alive() { inside "test -s $LAUNCH_PID && kill -0 \$(cat $LAUNCH_PID)" 2>/dev/null; }

[ "$(docker inspect -f '{{.State.Running}}' "$ROS_CONTAINER" 2>/dev/null)" = true ] || exit 0
for signal in INT TERM KILL; do
    alive || break
    inside "kill -$signal \$(cat $LAUNCH_PID)"
    for _ in $(seq 1 30); do alive || break; sleep 1; done
done
# Children orphaned by a SIGKILLed launch (component container, RRC, bridge, effects, vision; MAPPING:
# slam_toolbox and the standalone velocity smoother / collision monitor / lifecycle manager).
docker exec "$ROS_CONTAINER" pkill -TERM -f \
    'component_container_isolated|ros_robot_controller_node|minimal_motor_bridge|robot_agent.effects_agent|vision_worker.py|sllidar_node|rf2o_laser_odometry|ekf_node|slam_toolbox_node|nav2_velocity_smoother/velocity_smoother|nav2_collision_monitor/collision_monitor|nav2_lifecycle_manager/lifecycle_manager' || true
inside "rm -f $LAUNCH_PID /tmp/hsmibot-full-rrc.lock /tmp/hsmibot-full-bridge.lock" || true
exit 0
