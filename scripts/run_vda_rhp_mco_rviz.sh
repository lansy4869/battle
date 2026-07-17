#!/usr/bin/env bash
set -Eeuo pipefail

usage() {
  echo "Usage: $0 {fixed|adaptive}" >&2
  exit 2
}

[[ $# -eq 1 ]] || usage
mode=$1
case "$mode" in
  fixed) default_domain=152 ;;
  adaptive) default_domain=153 ;;
  *) usage ;;
esac

script_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)
workspace_root=$(cd "${script_dir}/.." && pwd -P)
map_base=/home/jetson/simple_f1tenth_drl/maps/mco
centerline_csv=/home/jetson/simple_f1tenth_drl/maps/mco_centerline.csv
rviz_config=${VDA_RHP_RVIZ_CONFIG:-"${workspace_root}/src/slash_sim/f1tenth_gym_ros_bridge/rviz/vda_rhp_mco.rviz"}
vehicle_contract="${workspace_root}/src/slash_navigation/vda_rhp_planner/config/vehicle.yaml"
vehicle_contract_sha256=ac5b5a12d6452c08e65155e42f9ef03fa6ca3df09493d031d0c3d84e9c7c13c7
domain=${ROS_DOMAIN_ID:-$default_domain}

if [[ ! "$domain" =~ ^[0-9]+$ ]] || (( domain < 120 || domain > 179 )); then
  echo "ROS_DOMAIN_ID must be an integer in the isolated simulation range 120..179." >&2
  exit 2
fi
if [[ -z ${DISPLAY:-} && -z ${WAYLAND_DISPLAY:-} ]]; then
  echo "No graphical display was detected. Run this command from the Jetson desktop terminal." >&2
  exit 3
fi

required_paths=(
  "${map_base}.yaml"
  "${map_base}.png"
  "$centerline_csv"
  "$rviz_config"
  "${workspace_root}/install/vda_rhp_msgs/share/vda_rhp_msgs/package.bash"
  "${workspace_root}/install/vda_rhp_core/share/vda_rhp_core/package.bash"
  "${workspace_root}/install/f1tenth_gym_ros_bridge/share/f1tenth_gym_ros_bridge/package.bash"
  "${workspace_root}/install/vda_rhp_planner/share/vda_rhp_planner/package.bash"
  "${workspace_root}/install/vda_rhp_benchmark/share/vda_rhp_benchmark/package.bash"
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
set -u

export ROS_DOMAIN_ID=$domain
export ROS_LOCALHOST_ONLY=1
export PYTHONDONTWRITEBYTECODE=1
export PYTHONPATH="${workspace_root}/src/slash_navigation/vda_rhp_core:${workspace_root}/src/slash_navigation/vda_rhp_planner:${workspace_root}/src/slash_sim/vda_rhp_benchmark:${workspace_root}/src/slash_sim/f1tenth_gym_ros_bridge:/home/jetson/f1tenth_gym/gym:${PYTHONPATH:-}"

# The benchmark bridge publishes odometry relative to centerline row 1.  RViz
# needs the inverse relationship as map -> odom so global map data and the
# relative vehicle TF can be rendered together.  Derive it from the CSV rather
# than duplicating the MCO start pose in this script.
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

log_dir=$(mktemp -d "/tmp/vda_rhp_mco_rviz.${mode}.XXXXXX")
relay_events_path="${log_dir}/relay_events.jsonl"
touch "$relay_events_path"
declare -a process_names=()
declare -a process_pids=()
cleanup_started=0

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
  if (( cleanup_started == 0 )); then
    cleanup_started=1
    echo
    echo "Stopping the visualization graph..."
    for pid in "${process_pids[@]}"; do
      kill -INT -- "-${pid}" 2>/dev/null || kill -INT "$pid" 2>/dev/null || true
    done
    for _ in 1 2 3 4 5; do
      local live=0
      for pid in "${process_pids[@]}"; do
        if kill -0 "$pid" 2>/dev/null; then
          live=1
        fi
      done
      (( live == 0 )) && break
      sleep 0.2
    done
    for pid in "${process_pids[@]}"; do
      kill -TERM -- "-${pid}" 2>/dev/null || kill -TERM "$pid" 2>/dev/null || true
    done
    for pid in "${process_pids[@]}"; do
      wait "$pid" 2>/dev/null || true
    done
  fi
  echo "Logs: $log_dir"
  exit "$status"
}
trap cleanup EXIT INT TERM HUP

echo "Starting VDA-RHP MCO ${mode} visualization on ROS domain ${ROS_DOMAIN_ID}."
echo "This is a visualization run, not timing or thesis benchmark evidence."
echo "Command authority is isolated: /drive_vda_shadow -> /drive_sim; /drive is unused."
echo "Close RViz or press Ctrl+C here to stop every process started by this script."
echo "Runtime logs: $log_dir"

start_process map_to_odom \
  ros2 run tf2_ros static_transform_publisher \
  "$map_odom_x" "$map_odom_y" 0 "$map_odom_yaw" 0 0 map odom

start_process bridge \
  ros2 run f1tenth_gym_ros_bridge f1tenth_gym_bridge --ros-args \
  -p benchmark_mode:=true \
  -p vehicle_contract_path:="$vehicle_contract" \
  -p vehicle_contract_sha256:="$vehicle_contract_sha256" \
  -p map_base:="$map_base" \
  -p centerline_csv:="$centerline_csv" \
  -p start_index:=1 \
  -p timestep:=0.02 \
  -p drive_topic:=/drive_sim \
  -p scan_topic:=/scan \
  -p odom_topic:=/odom \
  -p ground_truth_odom_topic:=/vda_benchmark/ground_truth/odom \
  -p auto_reset_on_collision:=false \
  -p command_timeout_s:=0.20 \
  -p publish_path:=true \
  -p publish_markers:=true \
  -p publish_map:=true \
  -p path_publish_stride:=10 \
  -p path_max_poses:=800 \
  -p map_publish_period:=5.0 \
  -p use_sim_time:=false

start_process controller \
  env OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1 \
  ros2 run vda_rhp_planner vda_rhp_controller --ros-args \
  -p output_topic:=/drive_vda_shadow \
  -p vehicle_contract_path:="$vehicle_contract" \
  -p mode:="$mode" \
  -p adaptive_minimum_fresh_clearance_m:=0.53 \
  -p adaptive_minimum_committed_progress:=0.30 \
  -p maximum_speed_mps:=1.0 \
  -p maximum_local_horizon_m:=4.0 \
  -p minimum_segments:=3 \
  -p minimum_remaining_distance_m:=0.35 \
  -p boundary_position_half_window_points:=2 \
  -p boundary_tangent_half_window_points:=3 \
  -p use_sim_time:=false

start_process relay \
  env VDA_RHP_EVENTS_PATH="$relay_events_path" \
  ros2 run vda_rhp_benchmark vda_rhp_run_case \
  --relay --input-topic /drive_vda_shadow --output-topic /drive_sim \
  --ros-args -p use_sim_time:=false

# Let immediate configuration/import failures surface before opening RViz.
sleep 2
for index in "${!process_pids[@]}"; do
  if ! kill -0 "${process_pids[$index]}" 2>/dev/null; then
    echo "${process_names[$index]} exited during startup:" >&2
    tail -n 40 "${log_dir}/${process_names[$index]}.log" >&2 || true
    exit 4
  fi
done

start_process rviz rviz2 -d "$rviz_config"
rviz_index=$((${#process_pids[@]} - 1))
rviz_pid=${process_pids[$rviz_index]}

while kill -0 "$rviz_pid" 2>/dev/null; do
  for index in 0 1 2 3; do
    if ! kill -0 "${process_pids[$index]}" 2>/dev/null; then
      echo "${process_names[$index]} stopped unexpectedly:" >&2
      tail -n 40 "${log_dir}/${process_names[$index]}.log" >&2 || true
      exit 4
    fi
  done
  sleep 1
done

if wait "$rviz_pid"; then
  exit 0
else
  rviz_status=$?
  echo "RViz exited with status ${rviz_status}:" >&2
  tail -n 40 "${log_dir}/rviz.log" >&2 || true
  exit "$rviz_status"
fi
