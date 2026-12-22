#!/usr/bin/env bash
# Start the minimal Pi-hosted KarV2 supervised manual controller.
# This does not launch ROS bringup, flash firmware, or energize traction power.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
ROS_WS="${REPO_ROOT}/ros_ws"
UROS_WS="/home/krishiv/uros_ws"
BIND_ADDRESS="${KARV2_MANUAL_WEB_BIND:-127.0.0.1}"
PORT="${KARV2_MANUAL_WEB_PORT:-8080}"

if [[ ! -f /opt/ros/jazzy/setup.bash || ! -f "${ROS_WS}/install/setup.bash" ]]; then
  echo "ERROR: ROS 2 Jazzy and the KarV2 ROS workspace must be built first." >&2
  exit 1
fi

set +u
source /opt/ros/jazzy/setup.bash
if [[ -f "${UROS_WS}/install/setup.bash" ]]; then
  source "${UROS_WS}/install/setup.bash"
fi
source "${ROS_WS}/install/setup.bash"
set -u

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
export KARV2_REPO_ROOT="${REPO_ROOT}"

exec ros2 run karv2_tools karv2_manual_web \
  --bind "${BIND_ADDRESS}" \
  --port "${PORT}" \
  --robot-profile "${REPO_ROOT}/config/robot_profile.yaml"
