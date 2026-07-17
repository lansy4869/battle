#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-141}"
ROS_LOCALHOST_ONLY=1
DRIVE_TOPIC="${DRIVE_TOPIC:-/vda_rhp/sim_drive}"
USE_RVIZ="${USE_RVIZ:-true}"
MAP_NAME="${MAP_NAME:-mco}"
MAP_ROOT="${MAP_ROOT:-/home/jetson/simple_f1tenth_drl/maps}"
F1TENTH_GYM_PYTHONPATH="${F1TENTH_GYM_PYTHONPATH:-/home/jetson/f1tenth_gym/gym}"

if [[ ! "${ROS_DOMAIN_ID}" =~ ^[0-9]+$ ]] \
    || (( ROS_DOMAIN_ID < 120 || ROS_DOMAIN_ID > 179 )); then
  echo "ROS_DOMAIN_ID must be an integer in the isolated simulation range 120..179" >&2
  exit 2
fi
if [[ "${ROS_LOCALHOST_ONLY}" != "1" ]]; then
  echo "ROS_LOCALHOST_ONLY must remain 1 for this simulation smoke" >&2
  exit 2
fi
if [[ "${DRIVE_TOPIC}" == "/drive" ]]; then
  echo "Refusing to use the production /drive topic" >&2
  exit 2
fi
if [[ "${USE_RVIZ}" != "true" && "${USE_RVIZ}" != "false" ]]; then
  echo "USE_RVIZ must be true or false" >&2
  exit 2
fi

MAP_BASE="${MAP_ROOT}/${MAP_NAME}"
CENTERLINE_CSV="${MAP_ROOT}/${MAP_NAME}_centerline.csv"
RACELINE_CSV="${MAP_ROOT}/${MAP_NAME}_raceline.csv"
BRIDGE_EXECUTABLE="${WS_ROOT}/install/f1tenth_gym_ros_bridge/lib/f1tenth_gym_ros_bridge/f1tenth_gym_bridge"
BATTLE_SCRIPT="${WS_ROOT}/src/slash_navigation/roboracer_china_2025/roboracer_china_2025/battle_fast2_node.py"
RVIZ_CONFIG="${WS_ROOT}/src/slash_sim/f1tenth_gym_ros_bridge/rviz/spielberg_battle.rviz"

required_paths=(
  "${MAP_BASE}.yaml"
  "${MAP_BASE}.png"
  "${CENTERLINE_CSV}"
  "${RACELINE_CSV}"
  "${F1TENTH_GYM_PYTHONPATH}/f110_gym/__init__.py"
  "${BRIDGE_EXECUTABLE}"
  "${BATTLE_SCRIPT}"
  "${RVIZ_CONFIG}"
  "${WS_ROOT}/install/vda_rhp_msgs/share/vda_rhp_msgs/package.bash"
  "${WS_ROOT}/install/vda_rhp_core/share/vda_rhp_core/package.bash"
  "${WS_ROOT}/install/f1tenth_gym_ros_bridge/share/f1tenth_gym_ros_bridge/package.bash"
)
for path in "${required_paths[@]}"; do
  if [[ ! -e "${path}" ]]; then
    echo "Required simulation asset is missing: ${path}" >&2
    exit 3
  fi
done

set +u
source /opt/ros/foxy/setup.bash
source "${WS_ROOT}/install/vda_rhp_msgs/share/vda_rhp_msgs/package.bash"
source "${WS_ROOT}/install/vda_rhp_core/share/vda_rhp_core/package.bash"
source "${WS_ROOT}/install/f1tenth_gym_ros_bridge/share/f1tenth_gym_ros_bridge/package.bash"
set -u

export ROS_DOMAIN_ID
export ROS_LOCALHOST_ONLY
export PYTHONPATH="${F1TENTH_GYM_PYTHONPATH}:${WS_ROOT}/src/slash_navigation/roboracer_china_2025:${PYTHONPATH:-}"

echo "Starting environment smoke only (not the 2025 RHP reproduction):"
echo "  map=${MAP_NAME} domain=${ROS_DOMAIN_ID} localhost_only=${ROS_LOCALHOST_ONLY}"
echo "  drive_topic=${DRIVE_TOPIC} rviz=${USE_RVIZ}"

exec ros2 launch f1tenth_gym_ros_bridge spielberg_battle_rviz.launch.py \
  bridge_executable:="${BRIDGE_EXECUTABLE}" \
  f1tenth_gym_pythonpath:="${F1TENTH_GYM_PYTHONPATH}" \
  rviz_config:="${RVIZ_CONFIG}" \
  map_base:="${MAP_BASE}" \
  centerline_csv:="${CENTERLINE_CSV}" \
  battle_fast2_script:="${BATTLE_SCRIPT}" \
  drive_topic:="${DRIVE_TOPIC}" \
  global_trajectory_csv:="${RACELINE_CSV}" \
  global_raceline_advisor_enabled:=false \
  minimum_time_speed_advisor_enabled:=false \
  mpc_advisor_enabled:=false \
  advisor_candidate_scoring_enabled:=false \
  advisor_reference_candidate_enabled:=false \
  advisor_guided_candidate_enabled:=false \
  raceline_local_planner_enabled:=false \
  racing_line_enabled:=false \
  racing_global_enabled:=false \
  adaptive_speed_enabled:=false \
  base_speed_scale:=1.2 \
  command_speed_limit:=1.5 \
  hard_speed_limit:=1.5 \
  nominal_straight_speed:=1.5 \
  minimum_speed:=0.5 \
  shield_enabled:=true \
  shield_shadow_mode:=false \
  shield_speed_only:=true \
  shield_max_speed:=1.5 \
  auto_reset_on_collision:=false \
  use_rviz:="${USE_RVIZ}" \
  battle_log_level:=warn \
  "$@"
