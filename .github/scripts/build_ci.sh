#!/usr/bin/env bash
set -eo pipefail

repo_root="${NAV3D_ROOT:-/workspaces/nav3d}"
cd "${repo_root}"

time_phase() {
  local TIMEFORMAT="[timing] $1: %3R seconds"
  shift
  time "$@"
}

source /opt/ros/jazzy/setup.bash
time_phase "Prepare PX4 sources" bash scripts/get_px4.sh --sitl-only
export PX4_AUTOPILOT_DIR="${repo_root}/PX4-Autopilot"

# Keep the build products on the bind-mounted workspace for the next CI steps.
time_phase "Build PX4 SITL" make -C "${PX4_AUTOPILOT_DIR}" -j2 px4_sitl_default

source "${NAV3D_PX4_MSGS_PREFIX:?Use the nav3d_ci Docker target}/local_setup.bash"
px4_msgs_prefix="$(ros2 pkg prefix px4_msgs)"
if [[ "${px4_msgs_prefix}" != "${NAV3D_PX4_MSGS_PREFIX}" ]]; then
  echo "Expected precompiled px4_msgs in ${NAV3D_PX4_MSGS_PREFIX}, found ${px4_msgs_prefix}." >&2
  exit 1
fi
echo "Using precompiled px4_msgs from ${px4_msgs_prefix}"
time_phase "Build ROS workspace" colcon --log-base log build --base-paths nav3d_* --build-base build \
  --install-base install --symlink-install --parallel-workers 2
