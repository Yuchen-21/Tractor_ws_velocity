#!/usr/bin/env bash
set -euo pipefail

linear_x_m_s="${1:-0.05}"
angular_z_rad_s="${2:-0.0}"
duration_s="${3:-2.0}"
rate_hz="${4:-10}"
cmd_vel_topic="${5:-/cmd_vel}"

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "${script_dir}/source_workspace.bash"

publish_zero() {
  local zero_twist
  zero_twist="{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"
  rostopic pub -1 "${cmd_vel_topic}" geometry_msgs/Twist "${zero_twist}" \
    >/dev/null 2>&1 || true
}

trap publish_zero EXIT INT TERM

twist="{linear: {x: ${linear_x_m_s}, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: ${angular_z_rad_s}}}"

echo "[tractor-velocity] cmd_vel timed test"
echo "  topic       = ${cmd_vel_topic}"
echo "  linear.x    = ${linear_x_m_s} m/s"
echo "  angular.z   = ${angular_z_rad_s} rad/s"
echo "  duration    = ${duration_s} s"
echo "  rate        = ${rate_hz} Hz"
echo "[tractor-velocity] confirm the vehicle is in a safe test condition before continuing"

set +e
timeout --foreground "${duration_s}s" \
  rostopic pub -r "${rate_hz}" "${cmd_vel_topic}" geometry_msgs/Twist "${twist}"
status=$?
set -e

if [ "${status}" -ne 0 ] && [ "${status}" -ne 124 ]; then
  echo "[tractor-velocity] rostopic publish failed with status ${status}" >&2
  exit "${status}"
fi

echo "[tractor-velocity] test complete; publishing zero cmd_vel"
