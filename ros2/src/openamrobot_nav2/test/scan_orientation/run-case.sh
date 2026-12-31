#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
set -eo pipefail
TEST_ROOT=${1:?Pass the isolated E2 workspace path}
TEST_CASE=${2:?Pass original or yaw-zero}
TEST_SCRIPTS=$(dirname "$(realpath -- "$0")")
case "$TEST_CASE" in
    original|yaw-zero) ;;
    *) exit 20 ;;
esac
TEST_OUT="$TEST_ROOT/runs/$TEST_CASE"
mkdir -p "$(dirname "$TEST_OUT")"
mkdir "$TEST_OUT"
cd "$TEST_OUT"
mkdir ros cache config colcon gz-default
install -d -m 700 runtime
export LC_ALL=C.UTF-8
export ROS_HOME="$TEST_OUT/ros" ROS_LOG_DIR="$TEST_OUT/ros"
export XDG_CACHE_HOME="$TEST_OUT/cache" XDG_CONFIG_HOME="$TEST_OUT/config"
export XDG_RUNTIME_DIR="$TEST_OUT/runtime" COLCON_HOME="$TEST_OUT/colcon"
export PYTHONDONTWRITEBYTECODE=1
unset ROS_STATIC_PEERS ROS_DISCOVERY_SERVER ROS_LOCALHOST_ONLY CYCLONEDDS_URI
unset FASTDDS_DEFAULT_PROFILES_FILE FASTRTPS_DEFAULT_PROFILES_FILE
export ROS_DOMAIN_ID=${SCAN165_DOMAIN_ID:-$((30 + RANDOM % 65))}
[[ $ROS_DOMAIN_ID =~ ^[3-9][0-9]$ ]] || exit 20
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
exec 9>>"/tmp/scan165-domain-$ROS_DOMAIN_ID.lock" || exit 20
flock -n 9 || { echo "Domain $ROS_DOMAIN_ID locked"; exit 20; }
TEST_RUN_ID=$(tr -d - </proc/sys/kernel/random/uuid)
TEST_NS="/scan165_$TEST_RUN_ID"
timeout 8s python3 - <<'PYTHON' || exit 20
import os
from pathlib import Path
import time
import rclpy

# Default DDS ports can reveal participants before graph discovery.
base = 7400 + 250 * int(os.environ['ROS_DOMAIN_ID'])
for table in (Path('/proc/net/udp'), Path('/proc/net/udp6')):
    if table.name == 'udp6' and not table.exists():
        continue
    for row in table.read_text().splitlines()[1:]:
        port = int(row.split()[1].split(':')[-1], 16)
        if base <= port < base + 250:
            raise SystemExit('ROS domain occupied (UDP port %d)' % port)

rclpy.init()
node = rclpy.create_node('scan165_probe')
time.sleep(2)
if node.get_node_names_and_namespaces() != [('scan165_probe', '/')]:
    raise SystemExit('ROS domain occupied')
node.destroy_node()
rclpy.shutdown()
PYTHON
export GZ_PARTITION="openamr165-sim-$TEST_RUN_ID-$TEST_CASE" GZ_IP=127.0.0.1
for tool in ros2 gz xacro setsid timeout ldd ps python3; do
    command -v "$tool" || exit 20
done
for pkg in openamrobot_description openamrobot_perception openamrobot_clearance_trials \
    ros_gz_sim ros_gz_bridge robot_state_publisher joint_state_publisher nav2_controller \
    nav2_graceful_controller nav2_rotation_shim_controller nav2_regulated_pure_pursuit_controller \
    dwb_core dwb_plugins dwb_critics; do
    ros2 pkg prefix "$pkg" || exit 20
done
python3 -c 'import rclpy, tf2_ros, openamrobot_clearance_trials.scene' || exit 20
export GZ_SIM_RESOURCE_PATH="$(ros2 pkg prefix openamrobot_description)/share"
export GZ_FUEL_CACHE_PATH="$TEST_OUT/cache/fuel"
export GZ_LOG_PATH="$TEST_OUT/gz-default"
unset DISPLAY WAYLAND_DISPLAY

TEST_SHARE=$(realpath "$TEST_SCRIPTS/../../..")
TEST_NAV_PARAMS="$TEST_SHARE/openamrobot_nav2/config/nav2_params.yaml"
TEST_FILTER_PARAMS="$TEST_SHARE/openamrobot_nav2/config/scan_body_filter_sim.yaml"
TEST_SYSTEM_PROFILE=$(ros2 pkg prefix nav2_controller) || exit 20
python3 "$TEST_SCRIPTS/models.py" "$TEST_ROOT"
TEST_PIDS=()
cleanup() {
    local pid signal failed=0
    for signal in INT TERM KILL; do
        local live=0
        for pid in "${TEST_PIDS[@]}"; do
            if kill -0 -- "-$pid" 2>/dev/null; then
                kill "-$signal" -- "-$pid" 2>/dev/null || true
                live=1
            fi
        done
        if (( ! live )); then break; fi
        sleep 1
    done
    for pid in "${TEST_PIDS[@]}"; do

        if kill -0 -- "-$pid" 2>/dev/null; then
            failed=1
            printf 'Process group %s: still running\n' "$pid"
        else
            printf 'Process group %s: no live processes\n' "$pid"
        fi
    done
    return "$failed"
}
trap 'cleanup > "$TEST_OUT/cleanup.log" 2>&1 || exit 30' EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
run_bg() {
    local name=$1
    shift
    setsid "$@" > "$TEST_OUT/$name.log" 2>&1 < /dev/null &
    TEST_PIDS+=("$!")
}

trap 'exit 20' ERR
set -x
TEST_INPUTS="$TEST_ROOT/inputs"
TEST_MODEL="$TEST_INPUTS/$TEST_CASE.urdf"
sha256sum "$TEST_MODEL" "$TEST_INPUTS/clearance.sdf" "$TEST_INPUTS/obstacle.sdf" "$TEST_NAV_PARAMS" "$TEST_FILTER_PARAMS"
gz sim --versions
run_bg gazebo gz sim -r -s --headless-rendering -v 3 "$TEST_INPUTS/clearance.sdf"
run_bg bridge ros2 run ros_gz_bridge parameter_bridge --ros-args \
    -p "config_file:=$TEST_SHARE/openamrobot_gazebo/config/gz_bridge.yaml"
run_bg robot-state ros2 run robot_state_publisher robot_state_publisher "$TEST_MODEL" \
    --ros-args -p use_sim_time:=true
run_bg joint-state ros2 run joint_state_publisher joint_state_publisher --ros-args -p use_sim_time:=true
run_bg scan-filter ros2 run openamrobot_perception scan_body_filter --ros-args \
    --params-file "$TEST_FILTER_PARAMS" -p use_sim_time:=true
timeout 35s ros2 run ros_gz_sim create -world clearance -file "$TEST_MODEL" \
    -name openamrobot -x 0 -y 0 -z 0.02 > spawn-robot.log 2>&1
timeout 6s gz model --list > gz-models-before.log 2>&1 || true
timeout 6s gz model -m openamrobot --pose > gz-pose-before.log 2>&1 || true

TEST_NAV_ACTIVE=0
if [[ -x "$TEST_SYSTEM_PROFILE/lib/nav2_controller/controller_server" ]]; then
    ldd -r "$TEST_SYSTEM_PROFILE/lib/nav2_controller/controller_server" > nav2-link.log 2>&1
    if grep -Eq "not found|undefined symbol" nav2-link.log; then exit 20; fi
    run_bg nav2 "$TEST_SYSTEM_PROFILE/lib/nav2_controller/controller_server" \
        --ros-args -r "/controller_server/change_state:=$TEST_NS/change_state" \
        -r "/controller_server/get_state:=$TEST_NS/get_state" \
        --params-file "$TEST_NAV_PARAMS" --params-file "$TEST_INPUTS/sim_time.yaml"
    if timeout 12s ros2 service call "$TEST_NS/change_state" lifecycle_msgs/srv/ChangeState \
        '{transition: {id: 1}}' > nav2-configure.log 2>&1 &&
        grep -q 'success=True' nav2-configure.log &&
        timeout 12s ros2 service call "$TEST_NS/change_state" lifecycle_msgs/srv/ChangeState \
        '{transition: {id: 3}}' > nav2-activate.log 2>&1 &&
        grep -q 'success=True' nav2-activate.log; then
        TEST_NAV_ACTIVE=1
        timeout 8s ros2 service call "$TEST_NS/get_state" lifecycle_msgs/srv/GetState \
            '{}' > controller-state.log 2>&1
        grep -q "label='active'" controller-state.log
    fi
fi

test "$TEST_NAV_ACTIVE" -eq 1 || exit 20
timeout 27s python3 "$TEST_SCRIPTS/capture.py" before.cdr.json.gz > before-capture.log || exit "$?"
timeout 25s ros2 run ros_gz_sim create -world clearance -file "$TEST_INPUTS/obstacle.sdf" \
    -name e2_obstacle -x 1.15 -y 0 -z 0 > spawn-obstacle.log 2>&1
timeout 6s gz model --list > gz-models-after.log 2>&1 || true
timeout 6s gz model -m openamrobot --pose > gz-pose-after.log 2>&1 || true
timeout 6s gz model -m e2_obstacle --pose > obstacle-pose.log 2>&1 || true
timeout 27s python3 "$TEST_SCRIPTS/capture.py" after.cdr.json.gz > after-capture.log || exit "$?"
for pid in "${TEST_PIDS[@]}"; do
    kill -0 "$pid" || exit 20
done
if (( TEST_NAV_ACTIVE )); then
    timeout 6s ros2 service call "$TEST_NS/change_state" lifecycle_msgs/srv/ChangeState \
        '{transition: {id: 4}}' > nav2-deactivate.log 2>&1 || exit 30
    timeout 6s ros2 service call "$TEST_NS/change_state" lifecycle_msgs/srv/ChangeState \
        '{transition: {id: 2}}' > nav2-cleanup.log 2>&1 || exit 30
    grep -q 'success=True' nav2-deactivate.log && grep -q 'success=True' nav2-cleanup.log || exit 30
fi
