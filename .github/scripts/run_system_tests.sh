#!/usr/bin/env bash
set -eo pipefail

repo_root="${NAV3D_ROOT:-/workspaces/nav3d}"
cd "${repo_root}"

source /opt/ros/jazzy/setup.bash
export PX4_AUTOPILOT_DIR="${repo_root}/PX4-Autopilot"
if [[ ! -f install/setup.bash || ! -x "${PX4_AUTOPILOT_DIR}/build/px4_sitl_default/bin/px4" ]]; then
  echo "Nav3D or PX4 SITL build is missing; run build_ci.sh first." >&2
  exit 1
fi
source install/setup.bash

export ROS_LOG_DIR="${repo_root}/log/system_tests/ros_logs"
report_dir="${repo_root}/log/system_tests"
mkdir -p "${ROS_LOG_DIR}"

scenarios_dir="$(ros2 pkg prefix nav3d_system_tests)/share/nav3d_system_tests/scenarios"
mapfile -t scenarios < <(find "${scenarios_dir}" -mindepth 1 -maxdepth 1 -type d -printf '%f\n' | sort)
if [[ ${#scenarios[@]} -eq 0 ]]; then
  echo "No system-test scenarios found in ${scenarios_dir}." >&2
  exit 1
fi

failed=()
for scenario in "${scenarios[@]}"; do
  if gz topic -l | grep -Eq '^/world/.*/clock$'; then
    echo "Another Gazebo world is already running; the ${scenario} test needs its own world." >&2
    exit 1
  fi

  report_file="${report_dir}/${scenario}.json"
  rm -f -- "${report_file}"
  echo "=== System test: ${scenario} ==="

  launch_exit_code=0
  timeout --signal=INT --kill-after=30s 900s \
    ros2 run nav3d_system_tests run_system_test "${scenario}" \
    gui:=false workspace_root:="${repo_root}" \
    2>&1 | tee "${report_dir}/${scenario}.log" || launch_exit_code=$?

  # The scenario report is authoritative even if move_group faults during shutdown.
  if python3 - "${report_file}" <<'PY'
import json
import sys
from pathlib import Path

report_path = Path(sys.argv[1])
if not report_path.is_file():
    raise SystemExit(f"The test did not write a report: {report_path}")
report = json.loads(report_path.read_text(encoding="utf-8"))
if report.get("passed") is not True:
    raise SystemExit(f"The test failed: {report.get('failure')}")
PY
  then
    echo "System test ${scenario} passed (launch exit ${launch_exit_code})."
  else
    failed+=("${scenario}")
  fi
done

if [[ ${#failed[@]} -gt 0 ]]; then
  echo "Failed system tests: ${failed[*]}" >&2
  exit 1
fi
