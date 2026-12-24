#!/usr/bin/env bash
# Unified disarmed bringup command across bench, mapping, localize, mission, and sim modes.
set -euo pipefail

MODE="bench"
MAP_YAML=""
MISSION_PROFILE=""
MCU_PORT="/dev/karv2_esp32"
MCU_BAUD="460800"
LIDAR_PORT="/dev/karv2_rplidar"
ALLOW_SIM_DRAFT="false"
USE_RVIZ="false"
LAUNCH_AGENT="true"
LAUNCH_LIDAR="true"

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
ROBOT_PROFILE="${REPO_ROOT}/config/robot_profile.yaml"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --mode) MODE="$2"; shift 2 ;;
    --map) MAP_YAML="$2"; shift 2 ;;
    --robot-profile) ROBOT_PROFILE="$2"; shift 2 ;;
    --mission-profile) MISSION_PROFILE="$2"; shift 2 ;;
    --mcu-port) MCU_PORT="$2"; shift 2 ;;
    --mcu-baud) MCU_BAUD="$2"; shift 2 ;;
    --lidar-port) LIDAR_PORT="$2"; shift 2 ;;
    --allow-sim-draft) ALLOW_SIM_DRAFT="true"; shift ;;
    --rviz) USE_RVIZ="true"; shift ;;
    --launch-agent) LAUNCH_AGENT="$2"; shift 2 ;;
    --launch-lidar) LAUNCH_LIDAR="$2"; shift 2 ;;
    -h|--help)
      echo "Usage: bringup.sh --mode {bench,mapping,localize,mission,sim} [--map <yaml>] [--mission-profile <yaml>] [--mcu-port <dev>] [--mcu-baud 460800] [--lidar-port <dev>] [--launch-agent true|false] [--launch-lidar true|false] [--allow-sim-draft] [--rviz]"
      exit 0
      ;;
    *) echo "Unknown option: $1" >&2; exit 2 ;;
  esac
done

case "$MODE" in
  bench|mapping|localize|mission|sim) ;;
  *) echo "ERROR: Invalid --mode '$MODE'. Use bench|mapping|localize|mission|sim" >&2; exit 2 ;;
esac

case "$LAUNCH_AGENT" in true|false) ;; *) echo "ERROR: --launch-agent must be true or false." >&2; exit 2 ;; esac
case "$LAUNCH_LIDAR" in true|false) ;; *) echo "ERROR: --launch-lidar must be true or false." >&2; exit 2 ;; esac

if [[ -z "$MISSION_PROFILE" ]]; then
  MISSION_PROFILE="${REPO_ROOT}/config/mission_igvc_draft.yaml"
fi
if [[ "$MODE" == "sim" && -z "$MAP_YAML" ]]; then
  MAP_YAML="${REPO_ROOT}/maps/igvc_draft_sim.yaml"
  ALLOW_SIM_DRAFT="true"
fi
if [[ ( "$MODE" == "localize" || "$MODE" == "mission" ) && -z "$MAP_YAML" ]]; then
  echo "ERROR: --map <map.yaml> is required for --mode ${MODE}." >&2
  exit 2
fi
if [[ "$MODE" == "mission" && ! -f "$MISSION_PROFILE" ]]; then
  echo "ERROR: Mission profile not found: $MISSION_PROFILE" >&2
  exit 1
fi
if [[ "$MODE" != "sim" ]]; then
  if [[ ! -e "$MCU_PORT" ]]; then
    echo "ERROR: MCU serial device missing (mcu=$MCU_PORT). Run ./scripts/doctor.sh." >&2
    exit 1
  fi
  if [[ "$LAUNCH_LIDAR" == "true" && "$MCU_PORT" -ef "$LIDAR_PORT" ]]; then
    echo "ERROR: ESP32 and LiDAR resolve to the same device." >&2
    exit 1
  fi
  if [[ "$LAUNCH_LIDAR" == "true" && ! -e "$LIDAR_PORT" ]]; then
    echo "ERROR: LiDAR serial device missing (lidar=$LIDAR_PORT) while --launch-lidar=true. Run ./scripts/doctor.sh or disable LiDAR launch." >&2
    exit 1
  fi
fi

# Local-only DDS discovery by default (never expose unauthenticated control to shared LAN)
# The native micro-ROS Agent on the verified Pi publishes its proxy entities
# in DDS domain 0. Keep live ROS clients aligned unless an Agent is explicitly
# configured for another domain in the same shell/service environment.
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
export KARV2_REPO_ROOT="${REPO_ROOT}"

LAUNCH_ARGS=(
  "mode:=${MODE}"
  "robot_profile:=${ROBOT_PROFILE}"
  "mission_profile:=${MISSION_PROFILE}"
  "mcu_port:=${MCU_PORT}"
  "mcu_baud:=${MCU_BAUD}"
  "lidar_port:=${LIDAR_PORT}"
  "allow_sim_draft:=${ALLOW_SIM_DRAFT}"
  "use_rviz:=${USE_RVIZ}"
  "launch_agent:=${LAUNCH_AGENT}"
  "launch_lidar:=${LAUNCH_LIDAR}"
)
if [[ -n "$MAP_YAML" ]]; then
  LAUNCH_ARGS+=("map_yaml:=${MAP_YAML}")
fi

if [[ -f /opt/ros/jazzy/setup.bash ]]; then
  set +u
  # shellcheck disable=SC1091
  source /opt/ros/jazzy/setup.bash
  if [[ -f "${KARV2_UROS_WS:-$HOME/uros_ws}/install/setup.bash" ]]; then
    # shellcheck disable=SC1091
    source "${KARV2_UROS_WS:-$HOME/uros_ws}/install/setup.bash"
  fi
  # shellcheck disable=SC1091
  source "${REPO_ROOT}/ros_ws/install/setup.bash"
  set -u
  exec ros2 launch karv2_bringup karv2_bringup.launch.py "${LAUNCH_ARGS[@]}"
elif command -v docker >/dev/null 2>&1; then
  if [[ "$MODE" != "sim" ]]; then
    echo "ERROR: On non-Ubuntu host without native ROS 2, only --mode sim runs inside container cleanly unless devices passed explicitly." >&2
    exit 1
  fi
  exec docker run --rm -it --net=host --ipc=host --user "$(id -u):$(id -g)" \
    -v "${REPO_ROOT}:/workspace" -w /workspace \
    -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID}" \
    -e ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE}" \
    -e RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION}" \
    --entrypoint bash "${KARV2_ROS_IMAGE:-karv2-robotics-jazzy:runtime}" -c \
    'source /opt/ros/jazzy/setup.bash && source /workspace/ros_ws/install/setup.bash && exec ros2 launch karv2_bringup karv2_bringup.launch.py "$@"' _ "${LAUNCH_ARGS[@]}"
else
  echo "ERROR: ROS 2 Jazzy environment not found." >&2
  exit 1
fi
