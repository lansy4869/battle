#!/usr/bin/env bash
set -Eeo pipefail

if [[ "$#" -ne 2 ]]; then
  echo "usage: $0 {0.30|1.20} runtime_logs/raised_wheel_RUN_ID" >&2
  exit 2
fi

V5_HW_MAX_SPEED_MPS="$1"
V5_HW_RUN_DIR="$2"
case "$V5_HW_MAX_SPEED_MPS" in
  0.30)
    V5_HW_MAX_ERPM="1384.2"
    V5_HW_DRIVER_MAX_ERPM="1384.201"
    ;;
  1.20)
    V5_HW_MAX_ERPM="5536.8"
    V5_HW_DRIVER_MAX_ERPM="5536.801"
    ;;
  *)
    echo "refusing unqualified speed: $V5_HW_MAX_SPEED_MPS" >&2
    exit 2
    ;;
esac
case "$V5_HW_RUN_DIR" in
  runtime_logs/raised_wheel_*)
    ;;
  *)
    echo "run directory must be a new runtime_logs/raised_wheel_* path" >&2
    exit 2
    ;;
esac
if [[ -e "$V5_HW_RUN_DIR" ]]; then
  echo "refusing to overwrite existing run directory: $V5_HW_RUN_DIR" >&2
  exit 2
fi
if [[ ! -e /dev/sensors/vesc || ! -e /dev/input/js0 ]]; then
  echo "required VESC or joystick device is missing" >&2
  exit 2
fi

V5_HW_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$V5_HW_ROOT"
mkdir -p "$V5_HW_RUN_DIR"

unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH
source /opt/ros/foxy/setup.bash
source "$V5_HW_ROOT/install_v5_hardware/local_setup.bash"
set -u
export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=0
export ROS_LOG_DIR="$V5_HW_ROOT/$V5_HW_RUN_DIR/ros"
export PYTHONDONTWRITEBYTECODE=1
mkdir -p "$ROS_LOG_DIR"

declare -a V5_HW_PIDS=()
declare -a V5_HW_LABELS=()
V5_HW_DRIVER_PID=""
V5_HW_STOPPING=0

start_process() {
  local label="$1"
  shift
  setsid -- "$@" >"$V5_HW_RUN_DIR/$label.log" 2>&1 &
  local pid="$!"
  V5_HW_PIDS+=("$pid")
  V5_HW_LABELS+=("$label")
  printf '%s pid=%s\n' "$label" "$pid"
}

signal_group() {
  local pid="$1"
  local signal="$2"
  kill "-$signal" -- "-$pid" 2>/dev/null || true
}

shutdown_all() {
  if [[ "$V5_HW_STOPPING" -ne 0 ]]; then
    return
  fi
  V5_HW_STOPPING=1
  trap - EXIT INT TERM
  set +e
  echo "supervisor: latching DISARMED and commanding zero"
  timeout 1s ros2 service call \
    /v5_hardware_guard/arm std_srvs/srv/SetBool "{data: false}" \
    >"$V5_HW_RUN_DIR/shutdown_disarm.log" 2>&1
  timeout --signal=INT 0.8s ros2 topic pub -r 50 \
    /v5_hw/commands/motor/speed std_msgs/msg/Float64 "{data: 0.0}" \
    >"$V5_HW_RUN_DIR/shutdown_zero_1.log" 2>&1

  local pid
  for pid in "${V5_HW_PIDS[@]}"; do
    if [[ "$pid" != "$V5_HW_DRIVER_PID" ]]; then
      signal_group "$pid" INT
    fi
  done
  sleep 0.25
  for pid in "${V5_HW_PIDS[@]}"; do
    if [[ "$pid" != "$V5_HW_DRIVER_PID" ]]; then
      signal_group "$pid" TERM
    fi
  done
  sleep 0.25
  for pid in "${V5_HW_PIDS[@]}"; do
    if [[ "$pid" != "$V5_HW_DRIVER_PID" ]]; then
      signal_group "$pid" KILL
    fi
  done
  timeout --signal=INT 0.8s ros2 topic pub -r 50 \
    /v5_hw/commands/motor/speed std_msgs/msg/Float64 "{data: 0.0}" \
    >"$V5_HW_RUN_DIR/shutdown_zero_2.log" 2>&1
  if [[ -n "$V5_HW_DRIVER_PID" ]]; then
    signal_group "$V5_HW_DRIVER_PID" INT
    sleep 0.25
    signal_group "$V5_HW_DRIVER_PID" TERM
    sleep 0.25
    signal_group "$V5_HW_DRIVER_PID" KILL
  fi
  wait 2>/dev/null || true
  echo "supervisor: all child processes stopped"
}
trap shutdown_all EXIT INT TERM

start_process lidar \
  ros2 launch livox_ros_driver2 msg_MID360_launch.py
start_process scan \
  ros2 run pointcloud_to_laserscan pointcloud_to_laserscan_node \
  --ros-args \
  -r cloud_in:=/livox/lidar/pointcloud \
  -r scan:=/scan_raw \
  -p queue_size:=4 \
  -p min_height:=0.05 \
  -p max_height:=0.30 \
  -p angle_min:=-3.14159 \
  -p angle_max:=3.14159 \
  -p angle_increment:=0.0043 \
  -p scan_time:=0.10 \
  -p range_min:=0.05 \
  -p range_max:=10.0 \
  -p use_inf:=true \
  -p inf_epsilon:=1.0
start_process scan_filter \
  python3 runtime_tools/v5_scan_self_filter_node.py \
  --ros-args \
  -p input_topic:=/scan_raw \
  -p output_topic:=/scan \
  -p sector_min_angle_rad:=-3.2 \
  -p sector_max_angle_rad:=3.2 \
  -p self_range_max_m:=0.45
start_process v5 \
  ros2 run roboracer_china_2025 mapless_rh_highspeed \
  --ros-args \
  -p scan_topic:=/scan \
  -p drive_topic:=/drive_v5_shadow \
  -p marker_topic:=/vda_rhp/v5_shadow/arrow \
  -p debug_scan_topic:=/vda_rhp/v5_shadow/front_scan \
  -p base_speed_scale:=1.65 \
  -p command_speed_limit:=3.2 \
  -p command_steering_limit:=0.4189 \
  -p use_reachability_core:=false \
  -p racing_line_enabled:=false \
  -p adaptive_speed_enabled:=true \
  -p adaptive_passthrough_ceiling_enabled:=true \
  -p adaptive_recovery_enabled:=true \
  -p adaptive_recovery_max_speed:=1.2 \
  -p adaptive_recovery_min_clearance:=0.08 \
  -p adaptive_recovery_max_steering_rate:=1.4 \
  -p adaptive_recovery_steering_ready_tolerance:=0.03 \
  -p adaptive_primary_fallback_enabled:=true \
  -p adaptive_primary_fallback_max_speed:=1.2 \
  -p adaptive_primary_fallback_min_clearance:=0.03 \
  -p adaptive_primary_fallback_min_front_clearance:=0.45 \
  -p adaptive_alternative_clearance_improvement:=0.08 \
  -p adaptive_recovery_scan_stride:=2 \
  -p hard_speed_limit:=3.2 \
  -p nominal_straight_speed:=3.2 \
  -p minimum_speed:=1.6 \
  -p preview_base_distance:=2.0 \
  -p preview_time:=1.0 \
  -p preview_min_distance:=3.0 \
  -p preview_max_distance:=7.0 \
  -p clearance_hard:=0.25 \
  -p clearance_free:=0.60 \
  -p clearance_speed_min:=1.6 \
  -p stopping_margin:=0.35 \
  -p reachability_max_speed:=2.5 \
  -p reachability_wheelbase:=0.25 \
  -p reachability_vehicle_width:=0.29 \
  -p reachability_max_steer:=0.4189 \
  -p reachability_steer_samples:=15 \
  -p reachability_base_margin:=0.10 \
  -p shield_enabled:=false \
  -p global_raceline_advisor_enabled:=false \
  -p minimum_time_speed_advisor_enabled:=false \
  -p mpc_advisor_enabled:=false \
  -p advisor_candidate_scoring_enabled:=false \
  -p advisor_reference_candidate_enabled:=false \
  -p advisor_guided_candidate_enabled:=false \
  -p racing_global_enabled:=false \
  -p raceline_local_planner_enabled:=false \
  -p use_sim_time:=false
start_process joy \
  ros2 run joy joy_node \
  --ros-args \
  -p device_id:=0 \
  -p deadzone:=0.01 \
  -p autorepeat_rate:=20.0 \
  -p coalesce_interval:=0.01
start_process guard \
  python3 runtime_tools/v5_hardware_guard_node.py \
  --ros-args \
  -p candidate_topic:=/drive_v5_shadow \
  -p scan_topic:=/scan \
  -p odom_topic:=/odom \
  -p joy_topic:=/joy \
  -p output_topic:=/v5_hw/ackermann_cmd \
  -p deadman_button:=5 \
  -p candidate_timeout_s:=0.30 \
  -p max_speed_mps:="$V5_HW_MAX_SPEED_MPS" \
  -p max_steering_rad:=0.22
sleep 3
for pid in "${V5_HW_PIDS[@]}"; do
  if ! kill -0 "$pid" 2>/dev/null; then
    echo "sensor-stage startup failure: child pid $pid exited" >&2
    exit 1
  fi
done
if ! python3 runtime_tools/v5_hardware_prearm_probe.py \
  --phase sensor \
  --duration 10.0 >"$V5_HW_RUN_DIR/sensor_prearm_probe.json"; then
  echo "sensor-stage pre-arm probe failed; VESC was not opened" >&2
  sed -n '1,300p' "$V5_HW_RUN_DIR/sensor_prearm_probe.json" >&2
  exit 1
fi

start_process converter \
  ros2 run vesc_ackermann ackermann_to_vesc_node \
  --ros-args \
  -r ackermann_cmd:=/v5_hw/ackermann_cmd \
  -r commands/motor/speed:=/v5_hw/commands/motor/speed \
  -r commands/servo/position:=/v5_hw/commands/servo/position \
  -p speed_to_erpm_gain:=4614.0 \
  -p speed_to_erpm_offset:=0.0 \
  -p steering_angle_to_servo_gain:=-1.2135 \
  -p steering_angle_to_servo_offset:=0.5304
sleep 0.5
start_process driver \
  ros2 run vesc_driver vesc_driver_node \
  --ros-args \
  -r commands/motor/duty_cycle:=/v5_hw/commands/motor/duty_cycle \
  -r commands/motor/current:=/v5_hw/commands/motor/current \
  -r commands/motor/brake:=/v5_hw/commands/motor/brake \
  -r commands/motor/speed:=/v5_hw/commands/motor/speed \
  -r commands/motor/position:=/v5_hw/commands/motor/position \
  -r commands/servo/position:=/v5_hw/commands/servo/position \
  -r sensors/core:=/v5_hw/sensors/core \
  -r sensors/imu:=/v5_hw/sensors/imu \
  -r sensors/imu/raw:=/v5_hw/sensors/imu/raw \
  -r sensors/servo_position_command:=/v5_hw/sensors/servo_position_command \
  -p port:=/dev/sensors/vesc \
  -p duty_cycle_min:=0.0 \
  -p duty_cycle_max:=0.0 \
  -p current_min:=0.0 \
  -p current_max:=0.0 \
  -p brake_min:=0.0 \
  -p brake_max:=0.0 \
  -p speed_min:=0.0 \
  -p speed_max:="$V5_HW_DRIVER_MAX_ERPM" \
  -p position_min:=0.0 \
  -p position_max:=0.0 \
  -p servo_min:=0.15 \
  -p servo_max:=0.85
V5_HW_DRIVER_PID="${V5_HW_PIDS[-1]}"
start_process odom \
  ros2 run vesc_ackermann vesc_to_odom_node \
  --ros-args \
  -r sensors/core:=/v5_hw/sensors/core \
  -r sensors/servo_position_command:=/v5_hw/sensors/servo_position_command \
  -r odom:=/odom \
  -p odom_frame:=odom \
  -p base_frame:=base_link \
  -p publish_tf:=false \
  -p use_servo_cmd_to_calc_angular_velocity:=true \
  -p speed_to_erpm_gain:=4614.0 \
  -p speed_to_erpm_offset:=0.0 \
  -p steering_angle_to_servo_gain:=-1.2135 \
  -p steering_angle_to_servo_offset:=0.5304 \
  -p wheelbase:=0.25

sleep 2
for pid in "${V5_HW_PIDS[@]}"; do
  if ! kill -0 "$pid" 2>/dev/null; then
    echo "startup failure: child pid $pid exited" >&2
    exit 1
  fi
done

if ! python3 runtime_tools/v5_hardware_prearm_probe.py \
  --phase full \
  --duration 4.0 >"$V5_HW_RUN_DIR/prearm_probe.json"; then
  echo "pre-arm probe failed; refusing to arm" >&2
  sed -n '1,260p' "$V5_HW_RUN_DIR/prearm_probe.json" >&2
  exit 1
fi

{
  printf 'mode=raised_wheel_guarded\n'
  printf 'max_speed_mps=%s\n' "$V5_HW_MAX_SPEED_MPS"
  printf 'qualified_max_erpm=%s\n' "$V5_HW_MAX_ERPM"
  printf 'driver_max_erpm=%s\n' "$V5_HW_DRIVER_MAX_ERPM"
  printf 'max_steering_rad=0.22\n'
  printf 'servo_min=0.15\n'
  printf 'servo_max=0.85\n'
  printf 'guard_initial_state=DISARMED\n'
  printf 'deadman_button=5\n'
  printf 'candidate_timeout_s=0.30\n'
  printf 'scan_timeout_s=0.20\n'
  printf 'odom_timeout_s=0.20\n'
  printf 'joy_timeout_s=0.20\n'
  printf 'scan_source=/livox/lidar/pointcloud\n'
  printf 'scan_height_min_m=0.05\n'
  printf 'scan_height_max_m=0.30\n'
  printf 'scan_time_s=0.10\n'
  printf 'scan_range_min_m=0.05\n'
  printf 'scan_self_filter_scope=RAISED_WHEEL_ONLY\n'
  printf 'scan_self_sector_min_angle_rad=-3.2\n'
  printf 'scan_self_sector_max_angle_rad=3.2\n'
  printf 'scan_self_range_max_m=0.45\n'
} >"$V5_HW_RUN_DIR/runtime_manifest.txt"

echo "supervisor: pre-arm probe PASS; READY but DISARMED"
wait -n
echo "supervisor: a child exited unexpectedly" >&2
exit 1
