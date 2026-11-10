#!/usr/bin/env bash
# Read-only bring-up status. Never subscribes to /full/set_motor (an extra subscriber blocks admission).
# Exit 0 only when every check is OK. The last line is READINESS=MOTION_READY|SUBSYSTEM_READY|NOT_READY.
set -uo pipefail
. "$(dirname "$(readlink -f "$0")")/common.sh"
OPS_DIR="$(dirname "$(readlink -f "$0")")/.."

FAILED=0 SUBSYSTEM_FAILED=0 MOTION_FAILED=0
# SUBSYSTEM_READY: registered map, service, ROS container, sensors/odometry nodes, Nav2 lifecycle (map_server,
# AMCL, ...), /scan_raw, TF map->odom->base_footprint. MOTION_READY additionally: START, LocalizationGuard READY,
# RRC + motor bridge, Gateway container and its graph/MQTT report.
group_of() {
    case "$1" in
        service|active_map|"$ROS_CONTAINER"|ros_graph|node:hsmibot_sllidar|node:hsmibot_rf2o|node:ekf_filter_node|\
lifecycle:*|tf:*|topic:/scan_raw) echo subsystem ;;
        start_pose|localization|node:ros_robot_controller|node:minimal_motor_bridge|topic:/full/motor_status|\
"$GATEWAY"|"log:$GATEWAY") echo motion ;;
        *) echo other ;;
    esac
}
row() {
    printf '%-22s %-5s %s\n' "$1" "$2" "$3"
    [ "$2" = OK ] && return
    FAILED=1
    case "$(group_of "$1")" in
        subsystem) SUBSYSTEM_FAILED=1 ;;
        motion) MOTION_FAILED=1 ;;
    esac
}

state=$(systemctl is-active hsmibot-robot.service 2>/dev/null || true)
row service "$([ "$state" = active ] && echo OK || echo FAIL)" "hsmibot-robot.service $state"
# Informational: MAPPING has no AMCL/Nav2, so those rows below FAIL by design while mapping.
row mode OK "$([ "$(mode_launch)" = "$MAPPING_LAUNCH" ] && echo MAPPING || echo NAVIGATION) (launch selected by $MODE_DIR/mode)"
# The same hash verification as the launch: only the registered map, never a path argument.
map_line=$(python3 -B - "$OPS_DIR" "$REPO" 2>/dev/null <<'PY'
import sys
sys.path.insert(0, sys.argv[1])
from robot_ops import active_map
report = active_map.inspect(sys.argv[2])
print(report['status'], report['map_name'] or report['code'], report['image_sha256'] or '')
PY
) || map_line="BLOCKED ACTIVE_MAP_CHECK_FAILED"
set -- $map_line
if [ "${1:-}" = REGISTERED ]; then
    row active_map OK "${2:-} image sha256 ${3:-} (hash-verified registration)"
else
    row active_map FAIL "${2:-ACTIVE_MAP_CHECK_FAILED}: no verified registered map"
fi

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
        timeout 5 ros2 topic echo /scan_raw --once --no-arr >/dev/null 2>&1 \
            && echo "topic:/scan_raw OK message within 5 s" || echo "topic:/scan_raw FAIL no message within 5 s"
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

if [ "$SUBSYSTEM_FAILED" = 0 ] && [ "$MOTION_FAILED" = 0 ]; then readiness=MOTION_READY
elif [ "$SUBSYSTEM_FAILED" = 0 ]; then readiness=SUBSYSTEM_READY
else readiness=NOT_READY
fi
echo "READINESS=$readiness (SUBSYSTEM_READY never authorizes motion; motion needs MOTION_READY and a Backend lease)"
exit "$FAILED"
