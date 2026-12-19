#!/usr/bin/env bash
# Run all automated software, firmware C core, and ROS 2 regression tests, preserving logs.
set -euo pipefail

SKIP_E2E=0
if [[ "${1:-}" == "--skip-e2e" ]]; then
  SKIP_E2E=1
fi

# Native Pi runs do not use Docker.  On development hosts where the Docker
# daemon cannot create bridge veth pairs, KARV2_DOCKER_NETWORK=host provides a
# reproducible equivalent using the same pinned image; the default remains the
# ordinary bridge network.
KARV2_DOCKER_NETWORK="${KARV2_DOCKER_NETWORK:-bridge}"

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
STAMP="$(date -u +%Y%m%dT%H%M%SZ)"
REPORT_DIR="${REPO_ROOT}/artifacts/test_reports/${STAMP}"
mkdir -p "${REPORT_DIR}"

# Keep native ROS tooling aligned with the Pi micro-ROS Agent's verified DDS
# domain. Individual simulation tests intentionally override their own domain.
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}"
# The native Pi image is verified with Fast DDS.  The containerized Jazzy
# regression image is verified with Cyclone DDS; select by execution surface
# unless the operator explicitly supplies RMW_IMPLEMENTATION.
if [[ -z "${RMW_IMPLEMENTATION:-}" ]]; then
  if [[ -f /opt/ros/jazzy/setup.bash ]]; then
    export RMW_IMPLEMENTATION="rmw_fastrtps_cpp"
  else
    export RMW_IMPLEMENTATION="rmw_cyclonedds_cpp"
  fi
else
  export RMW_IMPLEMENTATION
fi

echo "=== 1. Shell script syntax checks ==="
for s in "${REPO_ROOT}/scripts/"*.sh; do
  bash -n "$s"
done
echo "PASS: shell script syntax checks" | tee "${REPORT_DIR}/01_shell.log"

echo "=== 2. Firmware core C unit tests (ASan + UBSan) ==="
gcc -std=c11 -Wall -Wextra -Werror -fsanitize=address,undefined \
  -I"${REPO_ROOT}/firmware/core/include" \
  "${REPO_ROOT}/firmware/core/src/"*.c \
  "${REPO_ROOT}/firmware/tests/test_control_core.c" \
  -lm -o "${REPO_ROOT}/artifacts/test_control_core"
"${REPO_ROOT}/artifacts/test_control_core" | tee "${REPORT_DIR}/02_firmware_core.log"

echo "=== 3. ROS 2 Jazzy workspace tests ==="
if [[ -f /opt/ros/jazzy/setup.bash ]]; then
  (
    set +u
    # shellcheck disable=SC1091
    source /opt/ros/jazzy/setup.bash
    # shellcheck disable=SC1091
    source "${REPO_ROOT}/ros_ws/install/setup.bash"
    set -u
    cd "${REPO_ROOT}/ros_ws"
    colcon test --executor sequential \
      --packages-select karv2_description karv2_base karv2_bringup karv2_mission karv2_tools \
      --event-handlers console_direct+
    colcon test-result --all --verbose
  ) | tee "${REPORT_DIR}/03_ros_colcon_test.log"
else
  docker run --rm --network "${KARV2_DOCKER_NETWORK}" --user "$(id -u):$(id -g)" \
    -e ROS_DOMAIN_ID -e ROS_AUTOMATIC_DISCOVERY_RANGE -e RMW_IMPLEMENTATION \
    -v "${REPO_ROOT}:/workspace" -w /workspace/ros_ws \
    --entrypoint bash "${KARV2_ROS_IMAGE:-karv2-robotics-jazzy:runtime}" -c \
    "source /opt/ros/jazzy/setup.bash && source install/setup.bash && colcon test --executor sequential --packages-select karv2_description karv2_base karv2_bringup karv2_mission karv2_tools --event-handlers console_direct+ && colcon test-result --all --verbose" \
    | tee "${REPORT_DIR}/03_ros_colcon_test.log"
fi

echo "=== 4. Offline Doctor & Config Gate Validation ==="
"${REPO_ROOT}/scripts/doctor.sh" --offline --json | tee "${REPORT_DIR}/04_doctor.log"

if [[ "${SKIP_E2E}" -eq 0 ]]; then
  echo "=== 5. E2E Simulation Bringup, Nav2 Progression & STOP-Latch Test ==="
  if [[ -f /opt/ros/jazzy/setup.bash ]]; then
    (
      set +u
      # shellcheck disable=SC1091
      source /opt/ros/jazzy/setup.bash
      # shellcheck disable=SC1091
      source "${REPO_ROOT}/ros_ws/install/setup.bash"
      set -u
      python3 "${REPO_ROOT}/tests/test_e2e_sim_bringup.py"
    ) | tee "${REPORT_DIR}/05_e2e_sim.log"
  else
    docker run --rm --network "${KARV2_DOCKER_NETWORK}" --user "$(id -u):$(id -g)" \
      -e ROS_DOMAIN_ID -e ROS_AUTOMATIC_DISCOVERY_RANGE -e RMW_IMPLEMENTATION \
      -v "${REPO_ROOT}:/workspace" -w /workspace/ros_ws \
      --entrypoint bash "${KARV2_ROS_IMAGE:-karv2-robotics-jazzy:runtime}" -c \
      "source /opt/ros/jazzy/setup.bash && source install/setup.bash && python3 /workspace/tests/test_e2e_sim_bringup.py" \
      | tee "${REPORT_DIR}/05_e2e_sim.log"
  fi

  echo "=== 6. E2E Mapping Mode Lifecycle, Live CLI & Fault-Injection Tests ==="
  if [[ -f /opt/ros/jazzy/setup.bash ]]; then
    (
      set +u
      # shellcheck disable=SC1091
      source /opt/ros/jazzy/setup.bash
      # shellcheck disable=SC1091
      source "${REPO_ROOT}/ros_ws/install/setup.bash"
      set -u
      python3 "${REPO_ROOT}/tests/test_e2e_mapping_and_faults.py"
    ) | tee "${REPORT_DIR}/06_e2e_mapping_faults.log"
  else
    docker run --rm --network "${KARV2_DOCKER_NETWORK}" --user "$(id -u):$(id -g)" \
      -e ROS_DOMAIN_ID -e ROS_AUTOMATIC_DISCOVERY_RANGE -e RMW_IMPLEMENTATION \
      -v "${REPO_ROOT}:/workspace" -w /workspace/ros_ws \
      --entrypoint bash "${KARV2_ROS_IMAGE:-karv2-robotics-jazzy:runtime}" -c \
      "source /opt/ros/jazzy/setup.bash && source install/setup.bash && python3 /workspace/tests/test_e2e_mapping_and_faults.py" \
      | tee "${REPORT_DIR}/06_e2e_mapping_faults.log"
  fi

  echo "=== 7. Full Draft Course Simulation Checkpoint Test ==="
  if [[ -f /opt/ros/jazzy/setup.bash ]]; then
    (
      set +u
      # shellcheck disable=SC1091
      source /opt/ros/jazzy/setup.bash
      # shellcheck disable=SC1091
      source "${REPO_ROOT}/ros_ws/install/setup.bash"
      set -u
      python3 "${REPO_ROOT}/tests/test_e2e_full_course.py"
    ) | tee "${REPORT_DIR}/07_e2e_full_course.log"
  else
    docker run --rm --network "${KARV2_DOCKER_NETWORK}" --user "$(id -u):$(id -g)" \
      -e ROS_DOMAIN_ID -e ROS_AUTOMATIC_DISCOVERY_RANGE -e RMW_IMPLEMENTATION \
      -v "${REPO_ROOT}:/workspace" -w /workspace/ros_ws \
      --entrypoint bash "${KARV2_ROS_IMAGE:-karv2-robotics-jazzy:runtime}" -c \
      "source /opt/ros/jazzy/setup.bash && source install/setup.bash && python3 /workspace/tests/test_e2e_full_course.py" \
      | tee "${REPORT_DIR}/07_e2e_full_course.log"
  fi
fi

echo "ALL AUTOMATED SOFTWARE TESTS PASSED. Reports saved under ${REPORT_DIR}"
