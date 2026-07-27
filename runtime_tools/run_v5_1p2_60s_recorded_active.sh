#!/usr/bin/env bash
# Arm the prepared raised-wheel v5 chain and record a bounded 60 s run.

set -Eeo pipefail

if [[ "$#" -ne 1 ]]; then
  echo "usage: $0 runtime_logs/raised_wheel_1p2_60s_RUN_ID" >&2
  exit 2
fi

V5_RECORD_RUN_DIR="$1"
case "$V5_RECORD_RUN_DIR" in
  runtime_logs/raised_wheel_1p2_60s_*)
    ;;
  *)
    echo "refusing non-1.2/60s run directory: $V5_RECORD_RUN_DIR" >&2
    exit 2
    ;;
esac
if [[ ! -d "$V5_RECORD_RUN_DIR" ]]; then
  echo "prepared supervisor run directory is missing: $V5_RECORD_RUN_DIR" >&2
  exit 2
fi

V5_RECORD_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$V5_RECORD_ROOT"

V5_RECORD_BAG_DIR="$V5_RECORD_RUN_DIR/rosbag"
V5_RECORD_BAG_LOG="$V5_RECORD_RUN_DIR/rosbag_record.log"
V5_RECORD_ARM_REPORT="$V5_RECORD_RUN_DIR/arm_wait_1p2_60s_01.json"
V5_RECORD_ACTIVE_REPORT="$V5_RECORD_RUN_DIR/active_1p2_60s_probe_01.json"
V5_RECORD_DISARM_LOG="$V5_RECORD_RUN_DIR/disarm_after_1p2_60s_01.log"
V5_RECORD_GRAPH_LOG="$V5_RECORD_RUN_DIR/rosbag_graph_before_arm.txt"
for path in \
  "$V5_RECORD_BAG_DIR" \
  "$V5_RECORD_BAG_LOG" \
  "$V5_RECORD_ARM_REPORT" \
  "$V5_RECORD_ACTIVE_REPORT" \
  "$V5_RECORD_DISARM_LOG" \
  "$V5_RECORD_GRAPH_LOG"; do
  if [[ -e "$path" ]]; then
    echo "refusing to overwrite existing evidence: $path" >&2
    exit 2
  fi
done

unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH
source /opt/ros/foxy/setup.bash
source "$V5_RECORD_ROOT/install_v5_hardware/local_setup.bash"
export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=0
export PYTHONDONTWRITEBYTECODE=1

V5_RECORD_BAG_PID=""
stop_bag() {
  if [[ -z "$V5_RECORD_BAG_PID" ]]; then
    return
  fi
  kill -INT -- "-$V5_RECORD_BAG_PID" 2>/dev/null || true
  local attempt
  for attempt in {1..100}; do
    if ! kill -0 "$V5_RECORD_BAG_PID" 2>/dev/null; then
      wait "$V5_RECORD_BAG_PID" 2>/dev/null || true
      V5_RECORD_BAG_PID=""
      return
    fi
    sleep 0.1
  done
  kill -TERM -- "-$V5_RECORD_BAG_PID" 2>/dev/null || true
  sleep 1.0
  kill -KILL -- "-$V5_RECORD_BAG_PID" 2>/dev/null || true
  wait "$V5_RECORD_BAG_PID" 2>/dev/null || true
  V5_RECORD_BAG_PID=""
}

cleanup() {
  local original_status="$?"
  set +e
  timeout 4s ros2 service call \
    /v5_hardware_guard/arm std_srvs/srv/SetBool "{data: false}" \
    >"$V5_RECORD_DISARM_LOG" 2>&1
  sleep 1.0
  stop_bag
  return "$original_status"
}
trap cleanup EXIT INT TERM

V5_RECORD_TOPICS=(
  /scan_raw
  /scan
  /v5_hw/scan_self_masked_count
  /drive_v5_shadow
  /battle_fast2/adaptive_speed_debug
  /battle_fast2/front_clearance_m
  /v5_hardware_guard/armed
  /v5_hardware_guard/status
  /v5_hw/ackermann_cmd
  /v5_hw/commands/motor/speed
  /v5_hw/commands/servo/position
  /v5_hw/sensors/core
  /v5_hw/sensors/servo_position_command
  /odom
  /joy
)

setsid ros2 bag record \
  --qos-profile-overrides-path runtime_tools/v5_raised_wheel_rosbag_qos.yaml \
  -o "$V5_RECORD_BAG_DIR" \
  "${V5_RECORD_TOPICS[@]}" \
  >"$V5_RECORD_BAG_LOG" 2>&1 &
V5_RECORD_BAG_PID="$!"
sleep 2
if ! kill -0 "$V5_RECORD_BAG_PID" 2>/dev/null; then
  echo "rosbag recorder exited before arming" >&2
  exit 1
fi
if [[ ! -d "$V5_RECORD_BAG_DIR" ]]; then
  echo "rosbag output directory was not created" >&2
  exit 1
fi
ros2 node list --no-daemon --spin-time 3 -a >"$V5_RECORD_GRAPH_LOG"
if ! grep -Eq "^/(_ros2cli_rosbag2|rosbag2_recorder)$" \
  "$V5_RECORD_GRAPH_LOG"; then
  echo "expected rosbag recorder node was not discoverable" >&2
  exit 1
fi
for required_node in \
  /wall_following2 \
  /v5_hardware_guard \
  /ackermann_to_vesc_node \
  /vesc_driver \
  /vesc_to_odom_node; do
  if ! grep -Fxq "$required_node" "$V5_RECORD_GRAPH_LOG"; then
    echo "required node missing before arm: $required_node" >&2
    exit 1
  fi
done

python3 runtime_tools/v5_hardware_wait_and_arm.py \
  --button 5 \
  --hold 1.5 \
  --timeout 20.0 \
  >"$V5_RECORD_ARM_REPORT"
python3 runtime_tools/v5_hardware_active_probe.py \
  --duration 60.0 \
  --max-speed-mps 1.20 \
  --max-erpm 5536.8 \
  --readonly-observer-node _ros2cli_rosbag2 \
  --readonly-observer-node rosbag2_recorder \
  >"$V5_RECORD_ACTIVE_REPORT"
