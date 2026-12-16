#!/usr/bin/env bash
# Idempotent setup script for Raspberry Pi 5 (4 GB, Ubuntu Server 24.04 Noble ARM64, ROS 2 Jazzy).
# Supports --dry-run to inspect every step without modifying the system.
set -euo pipefail

DRY_RUN=0
UROS_WS="${KARV2_UROS_WS:-$HOME/uros_ws}"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --dry-run) DRY_RUN=1; shift ;;
    --uros-ws) UROS_WS="$2"; shift 2 ;;
    -h|--help)
      echo "Usage: bootstrap_pi.sh [--dry-run] [--uros-ws <path>]"
      exit 0
      ;;
    *) echo "Unknown option: $1" >&2; exit 2 ;;
  esac
done

run_cmd() {
  if [[ "$DRY_RUN" -eq 1 ]]; then
    echo "[DRY-RUN] $*"
  else
    "$@"
  fi
}

if [[ "$DRY_RUN" -eq 0 ]]; then
  if [[ ! -r /etc/os-release ]]; then
    echo "ERROR: Cannot read /etc/os-release" >&2
    exit 1
  fi
  # shellcheck disable=SC1091
  source /etc/os-release
  ARCH="$(uname -m)"
  if [[ "${ID:-}" != "ubuntu" || "${VERSION_ID:-}" != "24.04" || ( "$ARCH" != "aarch64" && "$ARCH" != "arm64" ) ]]; then
    echo "ERROR: Expected Ubuntu 24.04 ARM64, got ID=${ID:-?} VERSION_ID=${VERSION_ID:-?} ARCH=${ARCH}" >&2
    exit 1
  fi
  FREE_KB="$(df --output=avail / | tail -n 1 | tr -dc '0-9')"
  if (( FREE_KB < 6000000 )); then
    echo "ERROR: At least 6 GiB free disk space required on / (found $((FREE_KB / 1024)) MiB)." >&2
    exit 1
  fi
fi

echo "=== 1. Base OS packages & ROS 2 Jazzy official apt source ==="
run_cmd sudo apt-get update
run_cmd sudo apt-get install -y --no-install-recommends \
  ca-certificates curl gnupg locales software-properties-common \
  build-essential cmake git usbutils python3-venv python3-pip rsync
run_cmd sudo locale-gen en_US en_US.UTF-8
run_cmd sudo add-apt-repository -y universe

if [[ "$DRY_RUN" -eq 1 ]]; then
  echo "[DRY-RUN] install official ros2-apt-source deb or signed keyring for noble"
else
  ROS_APT_VER="$(curl -fsSL https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | python3 -c 'import sys,json; print(json.load(sys.stdin)["tag_name"])' || true)"
  if [[ -n "$ROS_APT_VER" ]]; then
    curl -fsSL -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_VER}/ros2-apt-source_${ROS_APT_VER}.noble_all.deb"
    sudo dpkg -i /tmp/ros2-apt-source.deb
    rm -f /tmp/ros2-apt-source.deb
  else
    sudo curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu noble main" | sudo tee /etc/apt/sources.list.d/ros2.list >/dev/null
  fi
fi

echo "=== 2. Install ROS 2 Jazzy headless autonomy stack (no desktop bloat) ==="
run_cmd sudo apt-get update
run_cmd sudo apt-get install -y --no-install-recommends \
  ros-jazzy-ros-base \
  ros-jazzy-navigation2 \
  ros-jazzy-nav2-bringup \
  ros-jazzy-nav2-collision-monitor \
  ros-jazzy-slam-toolbox \
  ros-jazzy-robot-localization \
  ros-jazzy-robot-state-publisher \
  ros-jazzy-xacro \
  ros-jazzy-tf2-tools \
  ros-jazzy-rosbag2 \
  ros-jazzy-diagnostic-updater \
  ros-jazzy-rmw-cyclonedds-cpp \
  ros-jazzy-cv-bridge \
  python3-colcon-common-extensions \
  python3-rosdep \
  python3-vcstool \
  python3-pytest \
  python3-yaml \
  python3-rich \
  python3-opencv

echo "=== 3. Native micro-ROS Agent (Jazzy) build in ${UROS_WS} ==="
if [[ "$DRY_RUN" -eq 1 ]]; then
  echo "[DRY-RUN] clone and build micro-ROS/micro_ros_setup (jazzy) -> micro_ros_agent in ${UROS_WS}"
else
  if [[ ! -d "${UROS_WS}/install/micro_ros_agent" ]]; then
    mkdir -p "${UROS_WS}/src"
    if [[ ! -d "${UROS_WS}/src/micro_ros_setup" ]]; then
      git clone -b jazzy https://github.com/micro-ROS/micro_ros_setup.git "${UROS_WS}/src/micro_ros_setup"
    fi
    # shellcheck disable=SC1091
    source /opt/ros/jazzy/setup.bash
    pushd "${UROS_WS}" >/dev/null
    sudo rosdep init 2>/dev/null || true
    rosdep update --rosdistro jazzy
    rosdep install --from-paths src --ignore-src -y --rosdistro jazzy
    colcon build --parallel-workers 2
    # shellcheck disable=SC1091
    source install/local_setup.bash
    ros2 run micro_ros_setup create_agent_ws.sh
    CMAKE_BUILD_PARALLEL_LEVEL=2 MAKEFLAGS="-j2" ros2 run micro_ros_setup build_agent.sh
    popd >/dev/null
  fi
fi

echo "=== 4. Python TUI venv (--system-site-packages) ==="
if [[ "$DRY_RUN" -eq 1 ]]; then
  echo "[DRY-RUN] create ${REPO_ROOT}/.venv and install textual"
else
  if [[ ! -d "${REPO_ROOT}/.venv" ]]; then
    python3 -m venv --system-site-packages "${REPO_ROOT}/.venv"
  fi
  "${REPO_ROOT}/.venv/bin/pip" install --upgrade pip
  "${REPO_ROOT}/.venv/bin/pip" install "textual>=0.85,<2.0"
fi

echo "=== 5. Permissions, udev rules, bounded journald, and systemd units ==="
run_cmd sudo usermod -aG dialout "${USER}"
run_cmd sudo install -m 0644 "${REPO_ROOT}/udev/99-karv2-devices.rules" /etc/udev/rules.d/99-karv2-devices.rules
run_cmd sudo udevadm control --reload-rules
run_cmd sudo udevadm trigger

if [[ "$DRY_RUN" -eq 1 ]]; then
  echo "[DRY-RUN] configure /etc/systemd/journald.conf.d/karv2.conf (SystemMaxUse=200M) and install systemd units"
else
  sudo mkdir -p /etc/systemd/journald.conf.d /etc/karv2
  printf "[Journal]\nSystemMaxUse=200M\nMaxRetentionSec=7day\n" | sudo tee /etc/systemd/journald.conf.d/karv2.conf >/dev/null
  sudo systemctl restart systemd-journald || true
  if [[ ! -f /etc/karv2/karv2.env ]]; then
    sed "s|^KARV2_REPO_ROOT=.*|KARV2_REPO_ROOT=${REPO_ROOT}|; s|^KARV2_UROS_WS=.*|KARV2_UROS_WS=${UROS_WS}|" \
      "${REPO_ROOT}/deploy/env/karv2.env.example" | sudo tee /etc/karv2/karv2.env >/dev/null
  fi
  sed "s|^User=.*|User=${USER}|" "${REPO_ROOT}/deploy/systemd/karv2-agent.service" | sudo tee /etc/systemd/system/karv2-agent.service >/dev/null
  sed "s|^User=.*|User=${USER}|" "${REPO_ROOT}/deploy/systemd/karv2-base.service" | sudo tee /etc/systemd/system/karv2-base.service >/dev/null
  sudo chmod 0644 /etc/systemd/system/karv2-agent.service /etc/systemd/system/karv2-base.service
  sudo systemctl daemon-reload
fi

echo "Bootstrap complete. Re-login if dialout group was newly added, then run scripts/build_all.sh."
