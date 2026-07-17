#!/usr/bin/env bash
set -euo pipefail

usage() {
  echo "Usage: $0 {aut|mco} {fixed|adaptive} [RESULTS_ROOT]" >&2
  exit 2
}

[[ $# -ge 2 && $# -le 3 ]] || usage
track=$1
mode=$2

case "${track}:${mode}" in
  aut:fixed)
    manifest_name=aut_rhp_fixed_lap.yaml
    run_id=rhp_aut_fixed_lap
    domain=144
    ;;
  aut:adaptive)
    manifest_name=aut_rhp_adaptive_lap.yaml
    run_id=rhp_aut_adaptive_lap
    domain=145
    ;;
  mco:fixed)
    manifest_name=mco_rhp_fixed_lap.yaml
    run_id=rhp_mco_fixed_lap
    domain=146
    ;;
  mco:adaptive)
    manifest_name=mco_rhp_adaptive_lap.yaml
    run_id=rhp_mco_adaptive_lap
    domain=147
    ;;
  *) usage ;;
esac

script_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)
workspace_root=$(cd "${script_dir}/.." && pwd -P)
manifest="${workspace_root}/src/slash_sim/vda_rhp_benchmark/config/cases/${manifest_name}"
results_root=${3:-"${workspace_root}/results/vda_rhp_${track}_${mode}_lap"}

[[ -f "$manifest" && ! -L "$manifest" ]] || {
  echo "Missing regular registered lap manifest: $manifest" >&2
  exit 3
}
[[ ! -e "$results_root" && ! -L "$results_root" ]] || {
  echo "Refusing to overwrite existing results root: $results_root" >&2
  exit 4
}
if grep -Eq '(^|[[:space:]])/drive([[:space:]]|$)' "$manifest"; then
  echo "Refusing lap manifest containing the public vehicle command topic" >&2
  exit 5
fi

set +u
source /opt/ros/foxy/setup.bash
source "${workspace_root}/install/setup.bash"
set -u

export PYTHONDONTWRITEBYTECODE=1
export PYTHONPATH="${workspace_root}/src/slash_navigation/vda_rhp_core:${workspace_root}/src/slash_navigation/vda_rhp_planner:${workspace_root}/src/slash_sim/vda_rhp_benchmark:${workspace_root}/src/slash_sim/f1tenth_gym_ros_bridge:/home/jetson/f1tenth_gym/gym:${PYTHONPATH:-}"

echo "Running isolated ${track}/${mode} VDA-RHP low-speed lap on ROS domain ${domain}."
echo "Command authority remains /drive_vda_shadow -> /drive_sim."

benchmark_command=(
  bash "${workspace_root}/scripts/run_vda_rhp_benchmark.sh"
  --manifest "$manifest"
  --results-root "$results_root"
  --entrypoint vda_rhp_run_case
  --run-id "$run_id"
  --method rhp_2025_functional
  --track "$track"
  --seed 1
  --domain "$domain"
  --vehicle-domain 10
  --ros-localhost-only 1
)
if "${benchmark_command[@]}"; then
  benchmark_status=0
else
  benchmark_status=$?
fi
if (( benchmark_status != 0 )); then
  echo "Lap benchmark failed with status ${benchmark_status}." >&2
  exit "$benchmark_status"
fi

metrics_path="${results_root}/${run_id}/rhp_2025_functional/${track}/seed_001/metrics.json"
if python3 - "$metrics_path" <<'PY'
# VDA_RHP_LAP_METRICS_VALIDATOR_BEGIN
import json
import math
from pathlib import Path
import sys


INVALID_LAP_RESULT_STATUS = 6


def reject_nonstandard_constant(token):
    raise ValueError("non-standard JSON constant: {}".format(token))


def reject_duplicate_keys(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError("duplicate JSON key: {}".format(key))
        result[key] = value
    return result


path = Path(sys.argv[1])
try:
    if path.is_symlink() or not path.is_file():
        raise ValueError("metrics.json is missing or is not a regular file")
    with path.open("r", encoding="utf-8") as stream:
        metrics = json.load(
            stream,
            parse_constant=reject_nonstandard_constant,
            object_pairs_hook=reject_duplicate_keys,
        )
    if not isinstance(metrics, dict):
        raise ValueError("metrics root must be a JSON object")
    if "lap_count" not in metrics:
        raise ValueError("lap_count is missing")
    lap_count = metrics["lap_count"]
    if isinstance(lap_count, bool) or not isinstance(lap_count, (int, float)):
        raise ValueError("lap_count must be a finite integral number")
    if isinstance(lap_count, float) and (
        not math.isfinite(lap_count) or not lap_count.is_integer()
    ):
        raise ValueError("lap_count must be a finite integral number")
    if lap_count < 1:
        raise ValueError("lap_count must be at least 1")
except (OSError, UnicodeError, json.JSONDecodeError, ValueError) as error:
    print("Invalid completed-lap evidence at {}: {}".format(path, error), file=sys.stderr)
    raise SystemExit(INVALID_LAP_RESULT_STATUS)

print("Verified completed-lap evidence: lap_count={}.".format(int(lap_count)))
# VDA_RHP_LAP_METRICS_VALIDATOR_END
PY
then
  echo "Completed-lap gate passed for ${track}/${mode}."
else
  metrics_status=$?
  exit "$metrics_status"
fi
