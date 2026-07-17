#!/usr/bin/env bash
set -euo pipefail

usage() {
  echo "Usage: $0 {fixed|adaptive} [RESULTS_ROOT]" >&2
  exit 2
}

[[ $# -ge 1 && $# -le 2 ]] || usage
mode=$1
case "$mode" in
  fixed)
    manifest_name=mco_rhp_fixed_60s.yaml
    run_id=rhp_mco_fixed_60s
    domain=142
    ;;
  adaptive)
    manifest_name=mco_rhp_adaptive_60s.yaml
    run_id=rhp_mco_adaptive_60s
    domain=143
    ;;
  *) usage ;;
esac

script_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)
workspace_root=$(cd "${script_dir}/.." && pwd -P)
manifest="${workspace_root}/src/slash_sim/vda_rhp_benchmark/config/cases/${manifest_name}"
results_root=${2:-"${workspace_root}/results/vda_rhp_${mode}_60s"}

[[ -f "$manifest" ]] || {
  echo "Missing registered simulation manifest: $manifest" >&2
  exit 3
}
[[ ! -e "$results_root" ]] || {
  echo "Refusing to overwrite existing results root: $results_root" >&2
  exit 4
}

set +u
source /opt/ros/foxy/setup.bash
source "${workspace_root}/install/setup.bash"
set -u

export PYTHONDONTWRITEBYTECODE=1
export PYTHONPATH="${workspace_root}/src/slash_navigation/vda_rhp_core:${workspace_root}/src/slash_navigation/vda_rhp_planner:${workspace_root}/src/slash_sim/vda_rhp_benchmark:${workspace_root}/src/slash_sim/f1tenth_gym_ros_bridge:/home/jetson/f1tenth_gym/gym:${PYTHONPATH:-}"

echo "Running isolated ${mode} VDA-RHP simulation on ROS domain ${domain}."
echo "Commands remain /drive_vda_shadow -> /drive_sim; /drive is forbidden."

exec bash "${workspace_root}/scripts/run_vda_rhp_benchmark.sh" \
  --manifest "$manifest" \
  --results-root "$results_root" \
  --entrypoint vda_rhp_run_case \
  --run-id "$run_id" \
  --method rhp_2025_functional \
  --track mco \
  --seed 1 \
  --domain "$domain" \
  --vehicle-domain 10 \
  --ros-localhost-only 1
