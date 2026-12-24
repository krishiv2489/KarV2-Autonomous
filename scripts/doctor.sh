#!/usr/bin/env bash
# Strictly read-only hardware, OS, power/thermal, serial, TF, and config health probe.
set -euo pipefail

JSON_MODE=0
OFFLINE=0
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --json) JSON_MODE=1; shift ;;
    --offline) OFFLINE=1; shift ;;
    -h|--help)
      echo "Usage: doctor.sh [--json] [--offline]"
      exit 0
      ;;
    *) echo "Unknown option: $1" >&2; exit 2 ;;
  esac
done

# Reserve stdout for exactly one report in machine-readable mode.
if [[ "$JSON_MODE" == 1 ]]; then exec 3>&1 1>&2; fi
echo "=== KarV2 System & Hardware Doctor (Read-Only) ==="
uname -a
if [[ -r /etc/os-release ]]; then
  # shellcheck disable=SC1091
  source /etc/os-release
  echo "OS       : ${PRETTY_NAME:-unknown} (id=${ID:-?}, ver=${VERSION_ID:-?})"
fi
echo "Disk /   : $(df -h --output=avail,pcent / | tail -n 1)"
echo "Groups   : $(id -Gn)"

if command -v vcgencmd >/dev/null 2>&1; then
  # vcgencmd may be installed while /dev/vcio is unavailable to the current
  # user.  Preserve that distinction: an unavailable reading is not evidence
  # of throttling and must not be reported as a non-zero throttle flag.
  THROT_RAW="$(vcgencmd get_throttled 2>/dev/null || true)"
  TEMP_RAW="$(vcgencmd measure_temp 2>/dev/null || true)"
  if [[ "$THROT_RAW" =~ (0x[0-9a-fA-F]+) ]]; then
    THROT="${BASH_REMATCH[1]}"
  else
    THROT="unavailable"
  fi
  if [[ "$TEMP_RAW" =~ (temp=[^[:space:]]+) ]]; then
    TEMP="${BASH_REMATCH[1]}"
  else
    TEMP="unavailable"
  fi
  echo "Pi Power : ${THROT} | Temp: ${TEMP}"
  if [[ "$THROT" != *"0x0" && "$THROT" != "unavailable" ]]; then
    echo "[WARN] Non-zero Pi throttled flags detected! Check 5V/5A PSU." >&2
  fi
fi

echo "--- Persistent Serial Adapters ---"
ls -l /dev/karv2_esp32 /dev/karv2_rplidar /dev/serial/by-id/* /dev/serial/by-path/* 2>/dev/null || echo "No persistent serial links detected"

if [[ "$JSON_MODE" == 1 ]]; then exec 1>&3 3>&-; fi

export KARV2_REPO_ROOT="${REPO_ROOT}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
EXTRA_ARGS=(doctor)
if [[ "$JSON_MODE" -eq 1 ]]; then EXTRA_ARGS+=(--json); fi
if [[ "$OFFLINE" -eq 1 ]]; then
  export PYTHONPATH="${REPO_ROOT}/ros_ws/src/karv2_base:${REPO_ROOT}/ros_ws/src/karv2_tools${PYTHONPATH:+:$PYTHONPATH}"
  exec python3 -B -m karv2_tools.doctor "${EXTRA_ARGS[@]}"
fi

# A Docker fallback cannot inspect host /dev from inside the container.
if [[ /dev/karv2_esp32 -ef /dev/karv2_rplidar ]]; then
  echo "ERROR: ESP32 and LiDAR resolve to the same device." >&2
  exit 1
fi

if [[ -f /opt/ros/jazzy/setup.bash && -f "${REPO_ROOT}/ros_ws/install/setup.bash" ]]; then
  set +u
  # shellcheck disable=SC1091
  source /opt/ros/jazzy/setup.bash
  # shellcheck disable=SC1091
  source "${REPO_ROOT}/ros_ws/install/setup.bash"
  set -u
  ros2 run karv2_tools karv2 "${EXTRA_ARGS[@]}"
elif command -v docker >/dev/null 2>&1 && [[ -f "${REPO_ROOT}/ros_ws/install/setup.bash" ]]; then
  docker run --rm --net=host --ipc=host --user "$(id -u):$(id -g)" -v "${REPO_ROOT}:/workspace" -w /workspace \
    -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID}" \
    -e ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE}" \
    -e RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION}" \
    --entrypoint bash "${KARV2_ROS_IMAGE:-karv2-robotics-jazzy:runtime}" -c \
    "source /opt/ros/jazzy/setup.bash && source /workspace/ros_ws/install/setup.bash && KARV2_REPO_ROOT=/workspace ros2 run karv2_tools karv2 ${EXTRA_ARGS[*]}"
else
  echo "ERROR: Live diagnostics require a built Jazzy workspace. Use --offline for local checks." >&2
  exit 1
fi
