#!/usr/bin/env bash
# Reproducible build orchestrator for KarV2-Autonomous (host C tests, ESP32 firmware, ROS 2 Jazzy workspace).
set -euo pipefail

MODE="all"
CLEAN=0
WORKERS="${KARV2_COLCON_WORKERS:-2}"
MICROROS_COMPONENT_SHA="5cd71f525eedc1e59a48e3a12184ba75b60b05b7"
IDF_DOCKER_IMAGE="${KARV2_IDF_IMAGE:-espressif/idf:v5.5.7}"
ROS_DOCKER_IMAGE="${KARV2_ROS_IMAGE:-karv2-robotics-jazzy:runtime}"

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --mode) MODE="$2"; shift 2 ;;
    --clean) CLEAN=1; shift ;;
    --workers) WORKERS="$2"; shift 2 ;;
    -h|--help)
      echo "Usage: build_all.sh [--mode all|ros|firmware|host-tests] [--clean] [--workers N]"
      exit 0
      ;;
    *) echo "Unknown option: $1" >&2; exit 2 ;;
  esac
done

case "$MODE" in
  all|ros|firmware|host-tests) ;;
  *) echo "Invalid --mode '$MODE'. Use all|ros|firmware|host-tests" >&2; exit 2 ;;
esac

mkdir -p "${REPO_ROOT}/artifacts"

build_host_tests() {
  echo "=== [build_all] Compiling & running native firmware core C tests ==="
  gcc -std=c11 -Wall -Wextra -Werror -fsanitize=address,undefined \
    -I"${REPO_ROOT}/firmware/core/include" \
    "${REPO_ROOT}/firmware/core/src/"*.c \
    "${REPO_ROOT}/firmware/tests/test_control_core.c" \
    -lm -o "${REPO_ROOT}/artifacts/test_control_core"
  "${REPO_ROOT}/artifacts/test_control_core"
}

sync_vendor_ros() {
  local sllidar_dir="${REPO_ROOT}/ros_ws/src/sllidar_ros2"
  if [[ ! -d "${sllidar_dir}/.git" ]]; then
    if command -v vcs >/dev/null 2>&1; then
      (cd "${REPO_ROOT}/ros_ws" && vcs import src < karv2.repos)
    elif command -v docker >/dev/null 2>&1; then
      docker run --rm --user "$(id -u):$(id -g)" -v "${REPO_ROOT}:/workspace" -w /workspace/ros_ws \
        --entrypoint bash "${ROS_DOCKER_IMAGE}" -c "vcs import src < karv2.repos"
    else
      echo "ERROR: sllidar_ros2 missing and neither vcs nor docker available." >&2
      exit 1
    fi
  fi
}

build_ros() {
  echo "=== [build_all] Building ROS 2 Jazzy workspace (workers=${WORKERS}) ==="
  sync_vendor_ros
  if [[ "$CLEAN" -eq 1 ]]; then
    rm -rf "${REPO_ROOT}/ros_ws/build" "${REPO_ROOT}/ros_ws/install" "${REPO_ROOT}/ros_ws/log"
  fi

  if [[ -f /opt/ros/jazzy/setup.bash ]]; then
    # Native Jazzy host (e.g. Raspberry Pi 5 Ubuntu 24.04)
    (
      set +u
      # shellcheck disable=SC1091
      source /opt/ros/jazzy/setup.bash
      if [[ -f "${KARV2_UROS_WS:-$HOME/uros_ws}/install/setup.bash" ]]; then
        # shellcheck disable=SC1091
        source "${KARV2_UROS_WS:-$HOME/uros_ws}/install/setup.bash"
      fi
      set -u
      cd "${REPO_ROOT}/ros_ws"
      colcon build --parallel-workers "${WORKERS}"
    )
  elif command -v docker >/dev/null 2>&1; then
    docker run --rm --user "$(id -u):$(id -g)" \
      -v "${REPO_ROOT}:/workspace" -w /workspace/ros_ws \
      --entrypoint bash "${ROS_DOCKER_IMAGE}" -c \
      "source /opt/ros/jazzy/setup.bash && colcon build --parallel-workers ${WORKERS}"
  else
    echo "ERROR: Neither native /opt/ros/jazzy nor Docker is available." >&2
    exit 1
  fi
}

ensure_microros_component() {
  local comp_dir="${REPO_ROOT}/firmware/components/micro_ros_espidf_component"
  if [[ ! -d "${comp_dir}/.git" ]]; then
    mkdir -p "${REPO_ROOT}/firmware/components"
    git clone -b jazzy https://github.com/micro-ROS/micro_ros_espidf_component.git "${comp_dir}"
  fi
  local cur_sha
  cur_sha="$(git -C "${comp_dir}" rev-parse HEAD)"
  if [[ "${cur_sha}" != "${MICROROS_COMPONENT_SHA}" ]]; then
    git -C "${comp_dir}" fetch origin
    git -C "${comp_dir}" checkout "${MICROROS_COMPONENT_SHA}"
  fi
}

build_firmware() {
  echo "=== [build_all] Building ESP32 firmware (ESP-IDF 5.5 + micro-ROS Jazzy) ==="
  ensure_microros_component
  if [[ "$CLEAN" -eq 1 ]]; then
    rm -rf "${REPO_ROOT}/firmware/build" "${REPO_ROOT}/firmware/sdkconfig"
  fi

  local build_cmd='
    set -euo pipefail
    unset AMENT_PREFIX_PATH ROS_DISTRO ROS_VERSION PYTHONPATH
    mkdir -p /tmp/idf_pip
    if [[ ! -x /tmp/idf_pip/bin/colcon ]]; then
      python3 -m pip install --quiet --disable-pip-version-check --target /tmp/idf_pip \
        catkin_pkg colcon-common-extensions lark "empy==3.3.4"
    fi
    export PYTHONPATH="/tmp/idf_pip"
    export PATH="/tmp/idf_pip/bin:${PATH}"
    export IDF_COMPONENT_MANAGER=0
    if [[ -d build && ! -f build/CMakeCache.txt ]]; then
      rm -rf build
    fi
    if [[ ! -f sdkconfig || ! -f build/CMakeCache.txt ]]; then
      idf.py set-target esp32
    fi
    idf.py build
    idf.py size
  '
  if [[ -n "${IDF_PATH:-}" && -f "${IDF_PATH}/export.sh" ]] && grep -qE '5\.5\.' "${IDF_PATH}/version.txt" 2>/dev/null; then
    (cd "${REPO_ROOT}/firmware" && bash -c "${build_cmd}")
  elif command -v docker >/dev/null 2>&1; then
    docker run --rm --user "$(id -u):$(id -g)" \
      -e HOME=/tmp/idf_home \
      -v "${REPO_ROOT}:/workspace" -w /workspace/firmware \
      "${IDF_DOCKER_IMAGE}" bash -c "mkdir -p /tmp/idf_home && . \$IDF_PATH/export.sh && ${build_cmd}"
  else
    echo "ERROR: Neither ESP-IDF 5.5 nor Docker (${IDF_DOCKER_IMAGE}) available." >&2
    exit 1
  fi

  local bin="${REPO_ROOT}/firmware/build/karv2_autonomous_mcu.bin"
  if [[ ! -f "${bin}" ]]; then
    echo "ERROR: Expected firmware binary not generated at ${bin}" >&2
    exit 1
  fi
  python3 - <<PY
import hashlib, json, pathlib, time
root = pathlib.Path("${REPO_ROOT}")
files = [
    root / "firmware/build/bootloader/bootloader.bin",
    root / "firmware/build/partition_table/partition-table.bin",
    root / "firmware/build/karv2_autonomous_mcu.bin",
]
manifest = {
    "built_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
    "idf_image": "${IDF_DOCKER_IMAGE}",
    "microros_component_sha": "${MICROROS_COMPONENT_SHA}",
    "artifacts": {},
}
for f in files:
    data = f.read_bytes()
    manifest["artifacts"][str(f.relative_to(root))] = {
        "size_bytes": len(data),
        "sha256": hashlib.sha256(data).hexdigest(),
    }
out = root / "artifacts/firmware_manifest.json"
out.write_text(json.dumps(manifest, indent=2))
print("Wrote", out)
print(json.dumps(manifest, indent=2))
PY
}

if [[ "$MODE" == "host-tests" || "$MODE" == "all" ]]; then
  build_host_tests
fi
if [[ "$MODE" == "ros" || "$MODE" == "all" ]]; then
  build_ros
fi
if [[ "$MODE" == "firmware" || "$MODE" == "all" ]]; then
  build_firmware
fi
