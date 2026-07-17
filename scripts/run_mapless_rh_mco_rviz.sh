#!/usr/bin/env bash
set -Eeuo pipefail

usage() {
  echo "Usage: $0 {baseline|hybrid}" >&2
  exit 2
}

[[ $# -eq 1 ]] || usage
mode=$1
case "$mode" in
  baseline) default_domain=160 ;;
  hybrid) default_domain=161 ;;
  *) usage ;;
esac

script_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)
workspace_root=$(cd "${script_dir}/.." && pwd -P)
map_base=/home/jetson/simple_f1tenth_drl/maps/mco
centerline_csv=/home/jetson/simple_f1tenth_drl/maps/mco_centerline.csv
rviz_config=${MAPLESS_RH_RVIZ_CONFIG:-"${workspace_root}/src/slash_sim/f1tenth_gym_ros_bridge/rviz/vda_rhp_mco.rviz"}
vehicle_contract="${workspace_root}/src/slash_navigation/vda_rhp_planner/config/vehicle.yaml"
vehicle_contract_sha256=ac5b5a12d6452c08e65155e42f9ef03fa6ca3df09493d031d0c3d84e9c7c13c7
domain=${ROS_DOMAIN_ID:-$default_domain}

if [[ ! "$domain" =~ ^[0-9]+$ ]] || (( domain < 120 || domain > 199 )); then
  echo "ROS_DOMAIN_ID must be an integer in the isolated range 120..199." >&2
  exit 2
fi
if [[ -z ${DISPLAY:-} && -z ${WAYLAND_DISPLAY:-} ]]; then
  echo "No graphical display detected. Run from a Jetson desktop terminal." >&2
  exit 3
fi

required_paths=(
  "${map_base}.yaml"
  "${map_base}.png"
  "$centerline_csv"
  "$rviz_config"
  "${workspace_root}/install/vda_rhp_msgs/share/vda_rhp_msgs/package.bash"
  "${workspace_root}/install/vda_rhp_core/share/vda_rhp_core/package.bash"
  "${workspace_root}/install/vda_rhp_planner/share/vda_rhp_planner/package.bash"
  "${workspace_root}/install/vda_rhp_benchmark/share/vda_rhp_benchmark/package.bash"
  "${workspace_root}/install/f1tenth_gym_ros_bridge/share/f1tenth_gym_ros_bridge/package.bash"
  "${workspace_root}/install/roboracer_china_2025/share/roboracer_china_2025/package.bash"
)
for path in "${required_paths[@]}"; do
  if [[ ! -e "$path" ]]; then
    echo "Required visualization asset is missing: $path" >&2
    exit 3
  fi
done

set +u
source /opt/ros/foxy/setup.bash
source "${workspace_root}/install/vda_rhp_msgs/share/vda_rhp_msgs/package.bash"
source "${workspace_root}/install/vda_rhp_core/share/vda_rhp_core/package.bash"
source "${workspace_root}/install/vda_rhp_planner/share/vda_rhp_planner/package.bash"
source "${workspace_root}/install/vda_rhp_benchmark/share/vda_rhp_benchmark/package.bash"
source "${workspace_root}/install/f1tenth_gym_ros_bridge/share/f1tenth_gym_ros_bridge/package.bash"
source "${workspace_root}/install/roboracer_china_2025/share/roboracer_china_2025/package.bash"
set -u

export ROS_DOMAIN_ID=$domain
export ROS_LOCALHOST_ONLY=1
export PYTHONDONTWRITEBYTECODE=1
export PYTHONPATH="${workspace_root}/src/slash_navigation/vda_rhp_core:${workspace_root}/src/slash_navigation/vda_rhp_planner:${workspace_root}/src/slash_navigation/roboracer_china_2025:${workspace_root}/src/slash_sim/vda_rhp_benchmark:${workspace_root}/src/slash_sim/f1tenth_gym_ros_bridge:/home/jetson/f1tenth_gym/gym:${PYTHONPATH:-}"

read -r map_odom_x map_odom_y map_odom_yaw < <(
  awk -F, '
    !/^#/ && NF >= 2 {
      valid += 1
      if (valid == 2) { x = $1; y = $2 }
      if (valid == 3) {
        print x, y, atan2($2 - y, $1 - x)
        exit
      }
    }
  ' "$centerline_csv"
)
if [[ -z ${map_odom_x:-} || -z ${map_odom_y:-} || -z ${map_odom_yaw:-} ]]; then
  echo "Could not derive the MCO start pose from $centerline_csv." >&2
  exit 3
fi

log_dir=$(mktemp -d "/tmp/mapless_rh_mco_rviz.${mode}.XXXXXX")
relay_events_path="${log_dir}/relay_events.jsonl"
touch "$relay_events_path"
declare -a process_names=()
declare -a process_pids=()

start_process() {
  local name=$1
  shift
  setsid "$@" >"${log_dir}/${name}.log" 2>&1 &
  process_names+=("$name")
  process_pids+=("$!")
}

cleanup() {
  local status=$?
  trap - EXIT INT TERM HUP
  echo
  echo "Stopping the Mapless-RH visualization graph..."
  for pid in "${process_pids[@]}"; do
    kill -INT -- "-${pid}" 2>/dev/null || kill -INT "$pid" 2>/dev/null || true
  done
  sleep 1
  for pid in "${process_pids[@]}"; do
    kill -TERM -- "-${pid}" 2>/dev/null || kill -TERM "$pid" 2>/dev/null || true
  done
  sleep 1
  for pid in "${process_pids[@]}"; do
    kill -KILL -- "-${pid}" 2>/dev/null || kill -KILL "$pid" 2>/dev/null || true
    wait "$pid" 2>/dev/null || true
  done
  echo "Logs: $log_dir"
  exit "$status"
}
trap cleanup EXIT INT TERM HUP

echo "Starting Mapless-RH MCO ${mode} RViz on ROS domain ${ROS_DOMAIN_ID}."
echo "Visualization only; this run is not benchmark evidence."
echo "Authority: /drive_vda_shadow -> /drive_sim; /drive is unused."
echo "Close RViz or press Ctrl+C here to stop all child processes."
echo "Logs: $log_dir"

start_process map_to_odom \
  ros2 run tf2_ros static_transform_publisher \
  "$map_odom_x" "$map_odom_y" 0 "$map_odom_yaw" 0 0 map odom

start_process bridge \
  ros2 run f1tenth_gym_ros_bridge f1tenth_gym_bridge --ros-args \
  -p benchmark_mode:=true \
  -p vehicle_contract_path:="$vehicle_contract" \
  -p vehicle_contract_sha256:="$vehicle_contract_sha256" \
  -p map_base:="$map_base" -p centerline_csv:="$centerline_csv" \
  -p start_index:=1 -p timestep:=0.02 \
  -p drive_topic:=/drive_sim -p scan_topic:=/scan -p odom_topic:=/odom \
  -p ground_truth_odom_topic:=/vda_benchmark/ground_truth/odom \
  -p auto_reset_on_collision:=false -p command_timeout_s:=0.20 \
  -p vehicle_length:=0.50 -p vehicle_width:=0.29 \
  -p vehicle_wheelbase:=0.25 -p vehicle_lf:=0.125 -p vehicle_lr:=0.125 \
  -p laser_x_offset:=0.12 -p publish_path:=true -p publish_markers:=true \
  -p publish_map:=true -p path_publish_stride:=10 -p path_max_poses:=800 \
  -p map_publish_period:=5.0 -p use_sim_time:=false

if [[ $mode == baseline ]]; then
  start_process controller \
    env OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1 \
    ros2 run vda_rhp_benchmark vda_rhp_battle_fast2_baseline --ros-args \
    -p scan_topic:=/scan -p drive_topic:=/drive_vda_shadow \
    -p marker_topic:=/vda_rhp/battle_fast2/arrow \
    -p debug_scan_topic:=/vda_rhp/battle_fast2/front_scan \
    -p use_sim_time:=false
else
  start_process controller \
    env OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1 \
    ros2 run roboracer_china_2025 mapless_rh_highspeed --ros-args \
    -p scan_topic:=/scan -p drive_topic:=/drive_vda_shadow \
    -p marker_topic:=/vda_rhp/mapless_rh_highspeed/arrow \
    -p debug_scan_topic:=/vda_rhp/mapless_rh_highspeed/front_scan \
    -p base_speed_scale:=1.65 -p command_speed_limit:=3.2 \
    -p command_steering_limit:=0.4189 -p use_reachability_core:=false \
    -p racing_line_enabled:=false -p adaptive_speed_enabled:=true \
    -p adaptive_passthrough_ceiling_enabled:=true \
    -p adaptive_recovery_enabled:=true -p adaptive_recovery_max_speed:=1.2 \
    -p adaptive_recovery_min_clearance:=0.08 \
    -p adaptive_recovery_max_steering_rate:=1.4 \
    -p adaptive_recovery_steering_ready_tolerance:=0.03 \
    -p adaptive_primary_fallback_enabled:=true \
    -p adaptive_primary_fallback_max_speed:=1.2 \
    -p adaptive_primary_fallback_min_clearance:=0.03 \
    -p adaptive_primary_fallback_min_front_clearance:=0.45 \
    -p adaptive_alternative_clearance_improvement:=0.08 \
    -p adaptive_recovery_scan_stride:=2 \
    -p hard_speed_limit:=3.2 -p nominal_straight_speed:=3.2 \
    -p minimum_speed:=1.6 -p preview_base_distance:=2.0 \
    -p preview_time:=1.0 -p preview_min_distance:=3.0 \
    -p preview_max_distance:=7.0 -p clearance_hard:=0.25 \
    -p clearance_free:=0.60 -p clearance_speed_min:=1.6 \
    -p stopping_margin:=0.35 -p reachability_max_speed:=2.5 \
    -p reachability_wheelbase:=0.25 -p reachability_vehicle_width:=0.29 \
    -p reachability_max_steer:=0.4189 -p reachability_steer_samples:=15 \
    -p reachability_base_margin:=0.10 -p shield_enabled:=false \
    -p global_raceline_advisor_enabled:=false \
    -p minimum_time_speed_advisor_enabled:=false -p mpc_advisor_enabled:=false \
    -p advisor_candidate_scoring_enabled:=false \
    -p advisor_reference_candidate_enabled:=false \
    -p advisor_guided_candidate_enabled:=false -p racing_global_enabled:=false \
    -p raceline_local_planner_enabled:=false \
    -p raceline_map_topic:=/mapless_rh/disabled/map \
    -p global_raceline_state_topic:=/mapless_rh/disabled/global_raceline_state \
    -p global_speed_state_topic:=/mapless_rh/disabled/global_speed_state \
    -p use_sim_time:=false
fi

start_process relay \
  env VDA_RHP_EVENTS_PATH="$relay_events_path" \
  ros2 run vda_rhp_benchmark vda_rhp_run_case \
  --relay --input-topic /drive_vda_shadow --output-topic /drive_sim \
  --ros-args -p use_sim_time:=false

sleep 2
for index in "${!process_pids[@]}"; do
  if ! kill -0 "${process_pids[$index]}" 2>/dev/null; then
    echo "${process_names[$index]} exited during startup:" >&2
    tail -n 50 "${log_dir}/${process_names[$index]}.log" >&2 || true
    exit 4
  fi
done

start_process rviz rviz2 -d "$rviz_config"
rviz_pid=${process_pids[$((${#process_pids[@]} - 1))]}
while kill -0 "$rviz_pid" 2>/dev/null; do
  for index in 0 1 2 3; do
    if ! kill -0 "${process_pids[$index]}" 2>/dev/null; then
      echo "${process_names[$index]} stopped unexpectedly:" >&2
      tail -n 50 "${log_dir}/${process_names[$index]}.log" >&2 || true
      exit 4
    fi
  done
  sleep 1
done
wait "$rviz_pid"
