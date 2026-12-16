#!/usr/bin/env bash
# Invoke KarV2 calibration CLI or Textual TUI.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
export KARV2_REPO_ROOT="${REPO_ROOT}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"

if [[ $# -eq 0 ]]; then
  set -- tui
elif [[ "$1" != "tui" && "$1" != "calibrate" ]]; then
  set -- calibrate "$@"
fi

if [[ -f "${REPO_ROOT}/.venv/bin/activate" ]]; then
  # shellcheck disable=SC1091
  source "${REPO_ROOT}/.venv/bin/activate"
fi

if [[ -f /opt/ros/jazzy/setup.bash && -f "${REPO_ROOT}/ros_ws/install/setup.bash" ]]; then
  set +u
  # shellcheck disable=SC1091
  source /opt/ros/jazzy/setup.bash
  # shellcheck disable=SC1091
  source "${REPO_ROOT}/ros_ws/install/setup.bash"
  set -u
  exec ros2 run karv2_tools karv2 --robot-profile "${REPO_ROOT}/config/robot_profile.yaml" --mission-profile "${REPO_ROOT}/config/mission_igvc_draft.yaml" "$@"
elif command -v docker >/dev/null 2>&1 && [[ -f "${REPO_ROOT}/ros_ws/install/setup.bash" ]]; then
  exec docker run --rm -it --net=host --ipc=host --user "$(id -u):$(id -g)" \
    -v "${REPO_ROOT}:/workspace" -w /workspace \
    -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID}" \
    -e ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE}" \
    -e RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION}" \
    -e KARV2_REPO_ROOT=/workspace \
    --entrypoint bash "${KARV2_ROS_IMAGE:-karv2-robotics-jazzy:runtime}" -c \
    'source /opt/ros/jazzy/setup.bash && source /workspace/ros_ws/install/setup.bash && exec ros2 run karv2_tools karv2 --robot-profile /workspace/config/robot_profile.yaml --mission-profile /workspace/config/mission_igvc_draft.yaml "$@"' _ "$@"
else
  echo "ERROR: Build ROS workspace first with ./scripts/build_all.sh --mode ros" >&2
  exit 1
fi
