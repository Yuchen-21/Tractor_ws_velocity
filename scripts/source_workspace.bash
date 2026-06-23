#!/usr/bin/env bash

# Source ROS and the nearest catkin workspace found above this script.
# Override discovery with TRACTOR_ROS_SETUP and TRACTOR_WS_SETUP when needed.

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ros_setup="${TRACTOR_ROS_SETUP:-/opt/ros/${ROS_DISTRO:-noetic}/setup.bash}"

find_workspace_setup() {
  local search_dir="${script_dir}"
  while [ "${search_dir}" != "/" ]; do
    if [ -f "${search_dir}/devel/setup.bash" ]; then
      printf '%s\n' "${search_dir}/devel/setup.bash"
      return 0
    fi
    search_dir="$(dirname -- "${search_dir}")"
  done
  return 1
}

if [ ! -f "${ros_setup}" ]; then
  echo "[tractor-velocity] ROS setup file not found: ${ros_setup}" >&2
  return 1 2>/dev/null || exit 1
fi

if [ -n "${TRACTOR_WS_SETUP:-}" ]; then
  workspace_setup="${TRACTOR_WS_SETUP}"
else
  workspace_setup="$(find_workspace_setup)" || {
    echo "[tractor-velocity] cannot find devel/setup.bash above ${script_dir}" >&2
    echo "[tractor-velocity] build the workspace or set TRACTOR_WS_SETUP=/path/to/devel/setup.bash" >&2
    return 1 2>/dev/null || exit 1
  }
fi

if [ ! -f "${workspace_setup}" ]; then
  echo "[tractor-velocity] workspace setup file not found: ${workspace_setup}" >&2
  return 1 2>/dev/null || exit 1
fi

source "${ros_setup}"
source "${workspace_setup}"
