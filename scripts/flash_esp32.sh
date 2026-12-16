#!/usr/bin/env bash
# Explicit, recovery-first ESP32 flash procedure for KarV2-Autonomous.
# NEVER auto-erases NVS; snapshots flash/partition/NVS before flashing; verifies SHA256.
set -euo pipefail

PORT=""
ALLOW_TTYUSB=0
CONFIRM_FLASH=0
MOTOR_DISCONNECTED=0
BAUD="460800"

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --port) PORT="$2"; shift 2 ;;
    --baud) BAUD="$2"; shift 2 ;;
    --allow-ttyusb) ALLOW_TTYUSB=1; shift ;;
    --confirm-flash-this-candidate) CONFIRM_FLASH=1; shift ;;
    --motor-power-disconnected) MOTOR_DISCONNECTED=1; shift ;;
    -h|--help)
      cat <<'EOF'
Usage: flash_esp32.sh --port /dev/serial/by-id/... --motor-power-disconnected --confirm-flash-this-candidate [--baud 460800] [--allow-ttyusb]

Safety requirements:
  1. Explicit unique serial device path (--port) required.
  2. Motor battery / power MUST be physically disconnected (--motor-power-disconnected).
  3. Explicit authorization (--confirm-flash-this-candidate) required.
  4. Saves current partition table + NVS + flash recovery backup with SHA256 before writing.
EOF
      exit 0
      ;;
    *) echo "Unknown option: $1" >&2; exit 2 ;;
  esac
done

if [[ -z "$PORT" ]]; then
  echo "ERROR: --port is required. Inspect ls -l /dev/serial/by-id/ first." >&2
  exit 2
fi
if [[ ! -e "$PORT" ]]; then
  echo "ERROR: Serial device not found: $PORT" >&2
  exit 1
fi
if [[ "$PORT" == /dev/ttyUSB* && "$ALLOW_TTYUSB" -ne 1 ]]; then
  echo "ERROR: Refusing ambiguous $PORT without --allow-ttyusb; prefer /dev/serial/by-id/... or /dev/karv2_esp32." >&2
  exit 2
fi
if [[ "$MOTOR_DISCONNECTED" -ne 1 ]]; then
  echo "ERROR: Confirm motor power is physically disconnected with --motor-power-disconnected." >&2
  exit 2
fi
if [[ "$CONFIRM_FLASH" -ne 1 ]]; then
  echo "ERROR: Explicit --confirm-flash-this-candidate authorization required." >&2
  exit 2
fi

BOOTLOADER="${REPO_ROOT}/firmware/build/bootloader/bootloader.bin"
PARTITIONS="${REPO_ROOT}/firmware/build/partition_table/partition-table.bin"
APP_BIN="${REPO_ROOT}/firmware/build/karv2_autonomous_mcu.bin"
for f in "$BOOTLOADER" "$PARTITIONS" "$APP_BIN"; do
  if [[ ! -f "$f" ]]; then
    echo "ERROR: Missing build artifact $f. Run ./scripts/build_all.sh --mode firmware first." >&2
    exit 1
  fi
done

ESPTOOL="esptool.py"
if ! command -v "$ESPTOOL" >/dev/null 2>&1; then
  if command -v esptool >/dev/null 2>&1; then
    ESPTOOL="esptool"
  else
    echo "ERROR: esptool.py / esptool not found in PATH." >&2
    exit 1
  fi
fi

STAMP="$(date -u +%Y%m%dT%H%M%SZ)"
BKP_DIR="${REPO_ROOT}/artifacts/flash_backups/${STAMP}"
mkdir -p "${BKP_DIR}"

echo "=== 1. Probing ESP32 chip & backing up current partitions/NVS to ${BKP_DIR} ==="
"$ESPTOOL" --chip esp32 --port "$PORT" flash_id 2>&1 | tee "${BKP_DIR}/flash_id.txt"

# The candidate partition table allocates a 2 MiB factory app, so a 1 MiB
# app-only dump is not a complete recovery artifact. Read the flash size from
# the probe output and preserve the complete chip image before any write.
FLASH_SIZE_LABEL="$(awk '/Detected flash size:/ {print $4}' "${BKP_DIR}/flash_id.txt" | tail -n 1)"
case "${FLASH_SIZE_LABEL}" in
  1MB) FLASH_SIZE_BYTES=$((1 * 1024 * 1024)) ;;
  2MB) FLASH_SIZE_BYTES=$((2 * 1024 * 1024)) ;;
  4MB) FLASH_SIZE_BYTES=$((4 * 1024 * 1024)) ;;
  8MB) FLASH_SIZE_BYTES=$((8 * 1024 * 1024)) ;;
  16MB) FLASH_SIZE_BYTES=$((16 * 1024 * 1024)) ;;
  *)
    echo "ERROR: Could not determine a supported flash size from ${BKP_DIR}/flash_id.txt (got '${FLASH_SIZE_LABEL:-missing}')." >&2
    exit 1
    ;;
esac
FLASH_SIZE_HEX="$(printf '0x%x' "${FLASH_SIZE_BYTES}")"
echo "Detected flash size: ${FLASH_SIZE_LABEL} (${FLASH_SIZE_HEX})"
"$ESPTOOL" --chip esp32 --port "$PORT" read_flash 0x000000 "${FLASH_SIZE_HEX}" "${BKP_DIR}/backup_full_flash.bin"
"$ESPTOOL" --chip esp32 --port "$PORT" read_flash 0x8000 0x1000 "${BKP_DIR}/backup_part_table.bin"
"$ESPTOOL" --chip esp32 --port "$PORT" read_flash 0x9000 0x6000 "${BKP_DIR}/backup_nvs_0x9000.bin"
"$ESPTOOL" --chip esp32 --port "$PORT" read_flash 0xf000 0x1000 "${BKP_DIR}/backup_phy_init_0xf000.bin"
"$ESPTOOL" --chip esp32 --port "$PORT" read_flash 0x10000 0x200000 "${BKP_DIR}/backup_factory_app_0x10000.bin"
sha256sum "${BKP_DIR}"/*.bin | tee "${BKP_DIR}/backup_sha256.txt"

echo "=== 2. Candidate firmware hashes ==="
sha256sum "$BOOTLOADER" "$PARTITIONS" "$APP_BIN" | tee "${BKP_DIR}/candidate_sha256.txt"

echo "=== 3. Writing bootloader + partition-table + app (NVS untouched!) ==="
"$ESPTOOL" --chip esp32 --port "$PORT" --baud "$BAUD" --before default_reset --after hard_reset \
  write_flash -z --flash_mode dio --flash_freq 40m --flash_size "${FLASH_SIZE_LABEL}" \
  0x1000 "$BOOTLOADER" \
  0x8000 "$PARTITIONS" \
  0x10000 "$APP_BIN"

echo "Flash complete. MCU boots DISARMED. Verify via micro_ros_agent + ./scripts/doctor.sh."
