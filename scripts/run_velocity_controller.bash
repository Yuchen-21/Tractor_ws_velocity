#!/usr/bin/env bash
set -euo pipefail

config_file=""
if [ "$#" -gt 0 ] && [[ "$1" != *":="* ]]; then
  config_file="$1"
  shift
fi

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "${script_dir}/source_workspace.bash"

echo "[tractor-velocity] launch velocity controller"
echo "[tractor-velocity] start tractor_can_adapter first; this script only starts the controller"
if [ -n "${config_file}" ]; then
  echo "[tractor-velocity] config_file = ${config_file}"
  roslaunch tractor_velocity_controller tractor_velocity_controller.launch \
    config_file:="${config_file}" \
    "$@"
else
  roslaunch tractor_velocity_controller tractor_velocity_controller.launch "$@"
fi
