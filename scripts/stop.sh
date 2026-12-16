#!/usr/bin/env bash
# Request STOP across ROS 2 Mission, Base Supervisor, and MCU before supervised shutdown.
# NOTE: Transport-level STOP confirmation is NEVER physical proof of motor power cutoff.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
export KARV2_REPO_ROOT="${REPO_ROOT}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"

echo "=== Requesting STOP across KarV2 stack (ROS_DOMAIN_ID=${ROS_DOMAIN_ID}) ==="
if [[ -f /opt/ros/jazzy/setup.bash && -f "${REPO_ROOT}/ros_ws/install/setup.bash" ]]; then
  set +u
  # shellcheck disable=SC1091
  source /opt/ros/jazzy/setup.bash
  # shellcheck disable=SC1091
  source "${REPO_ROOT}/ros_ws/install/setup.bash"
  set -u
  ros2 run karv2_tools karv2 stop || echo "WARN: ROS stop request failed or nodes offline." >&2
elif command -v docker >/dev/null 2>&1 && [[ -f "${REPO_ROOT}/ros_ws/install/setup.bash" ]]; then
  docker run --rm --net=host --ipc=host --user "$(id -u):$(id -g)" \
    -v "${REPO_ROOT}:/workspace" -w /workspace \
    -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID}" \
    -e ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE}" \
    -e RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION}" \
    -e KARV2_REPO_ROOT=/workspace \
    --entrypoint bash "${KARV2_ROS_IMAGE:-karv2-robotics-jazzy:runtime}" -c \
    "source /opt/ros/jazzy/setup.bash && source /workspace/ros_ws/install/setup.bash && ros2 run karv2_tools karv2 stop" \
    || echo "WARN: ROS stop request failed or nodes offline." >&2
fi

if command -v systemctl >/dev/null 2>&1; then
  if systemctl is-active --quiet karv2-base.service 2>/dev/null; then
    sudo systemctl stop karv2-base.service || true
  fi
fi

echo "STOP requested. Verify physical motor inhibit/disconnect before touching wheels."
