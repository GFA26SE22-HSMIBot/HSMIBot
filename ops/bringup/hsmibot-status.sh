#!/usr/bin/env bash
# Read-only bring-up status. Never subscribes to /full/set_motor (an extra subscriber blocks admission).
# Exit 0 only when every check is OK.
set -uo pipefail
. "$(dirname "$(readlink -f "$0")")/common.sh"

FAILED=0
row() { printf '%-22s %-5s %s\n' "$1" "$2" "$3"; [ "$2" = OK ] || FAILED=1; }

state=$(systemctl is-active hsmibot-robot.service 2>/dev/null || true)
row service "$([ "$state" = active ] && echo OK || echo FAIL)" "hsmibot-robot.service $state"
# Informational: MAPPING has no AMCL/Nav2, so those rows below FAIL by design while mapping.
row mode OK "$([ "$(mode_launch)" = "$MAPPING_LAUNCH" ] && echo MAPPING || echo NAVIGATION) (launch selected by $MODE_DIR/mode)"

for name in "$ROS_CONTAINER" "$GATEWAY" "$TELEMETRY"; do
    info=$(docker inspect -f '{{.State.Status}} restart={{.HostConfig.RestartPolicy.Name}} restarts={{.RestartCount}}' "$name" 2>/dev/null || echo missing)
    row "$name" "$([ "${info%% *}" = running ] && echo OK || echo FAIL)" "$info"
done

pose_file="$REPO/ros2_ws/src/navigation/config/start-pose.json"
if [ -e "$pose_file" ] || [ -L "$pose_file" ]; then
    pose_state=$(docker exec -e PYTHONPATH=/home/ubuntu/ros2_ws/src/robot_agent "$ROS_CONTAINER" python3 -B -c '
from robot_agent.start_pose import configured_start
try:
    print(configured_start()[0])
except Exception:
    print("START_POSE_INVALID")
' 2>/dev/null) || pose_state=START_POSE_INVALID
    row start_pose "$([ "$pose_state" = START_POSE_CONFIGURED ] && echo OK || echo FAIL)" "$pose_state (configuration only)"
else
    row start_pose FAIL "START_POSE_UNCONFIGURED: AMCL waits for /initialpose"
fi

if [ "$(docker inspect -f '{{.State.Running}}' "$ROS_CONTAINER" 2>/dev/null)" = true ]; then
    while read -r name verdict detail; do row "$name" "$verdict" "$detail"; done < <(docker exec "$ROS_CONTAINER" bash -c '
        source /opt/ros/humble/setup.bash
        nodes=$(timeout 10 ros2 node list 2>/dev/null)
        for node in hsmibot_sllidar hsmibot_rf2o ekf_filter_node ros_robot_controller minimal_motor_bridge robot_agent_effects; do
            echo "$nodes" | grep -qx "/$node" && echo "node:$node OK" || echo "node:$node FAIL"
        done
        for node in map_server amcl planner_server controller_server bt_navigator velocity_smoother collision_monitor; do
            s=$(timeout 5 ros2 lifecycle get /$node 2>/dev/null | head -1)
            case "$s" in active*) echo "lifecycle:$node OK $s $([ "$node" = amcl ] && echo AMCL_ACTIVE)";; *) echo "lifecycle:$node FAIL ${s:-unreachable}";; esac
        done
        tf=$(timeout 6 ros2 run tf2_ros tf2_echo map base_footprint 2>/dev/null | grep -m1 "Translation")
        [ -n "$tf" ] && echo "tf:map->base_footprint OK $tf (TF only)" || echo "tf:map->base_footprint FAIL missing TF"
        localization=$(timeout 6 ros2 topic echo /full/localization_status std_msgs/msg/String --once --field data 2>/dev/null)
        case "$localization" in
            *LOCALIZATION_READY*) echo "localization OK $localization" ;;
            *) echo "localization FAIL ${localization:-LOCALIZATION_UNVERIFIED: no fresh Gateway observation}" ;;
        esac
        motor=$(timeout 5 ros2 topic echo /full/motor_status --once 2>/dev/null | head -1)
        [ -n "$motor" ] && echo "topic:/full/motor_status OK $motor" || echo "topic:/full/motor_status FAIL silent"
    ')
else
    row ros_graph FAIL "ROS container not running"
fi

for name in "$GATEWAY" "$TELEMETRY"; do
    line=$(docker logs --tail 40 "$name" 2>&1 | grep -E 'FULL_NAVIGATION|TELEMETRY|BLOCKED|Error' | tail -1)
    if [ -z "$line" ] || echo "$line" | grep -qE 'BLOCKED|Error|graph_ready=False|mqtt_ready=False|faulted=True'; then
        row "log:$name" FAIL "${line:-no status line yet}"
    else
        row "log:$name" OK "$line"
    fi
done

exit "$FAILED"
