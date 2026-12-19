#!/usr/bin/env bash
# Deploy KarV2-Autonomous source & configs to Raspberry Pi over SSH/rsync safely.
# Never deletes remote files, never copies x86_64 builds or local secrets, creates backup first.
set -euo pipefail

HOST=""
REMOTE_DIR="/home/krishiv/KarV2-Autonomous"
DRY_RUN=0
SYNC_PROFILE=0

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --host) HOST="$2"; shift 2 ;;
    --remote-dir) REMOTE_DIR="$2"; shift 2 ;;
    --dry-run) DRY_RUN=1; shift ;;
    --sync-profile) SYNC_PROFILE=1; shift ;;
    -h|--help)
      echo "Usage: deploy_pi.sh --host <user@pi_host> [--remote-dir /home/krishiv/KarV2-Autonomous] [--dry-run] [--sync-profile]"
      echo "  --sync-profile  overwrite only config/robot_profile.yaml after the protected backup"
      exit 0
      ;;
    *) echo "Unknown option: $1" >&2; exit 2 ;;
  esac
done

if [[ -z "$HOST" ]]; then
  echo "ERROR: --host <user@pi_host> is required." >&2
  exit 2
fi

RSYNC_OPTS=(-avz --progress --itemize-changes)
if [[ "$DRY_RUN" -eq 1 ]]; then
  RSYNC_OPTS+=(--dry-run)
fi

STAMP="$(date -u +%Y%m%dT%H%M%SZ)"
if [[ "$DRY_RUN" -eq 0 ]]; then
  echo "=== Creating remote pre-deploy backup on ${HOST} ==="
  ssh -o ConnectTimeout=8 "$HOST" "mkdir -p '${REMOTE_DIR}' && if [ -d '${REMOTE_DIR}/config' ]; then mkdir -p '${REMOTE_DIR}_backups' && tar -czf '${REMOTE_DIR}_backups/pre_deploy_${STAMP}.tar.gz' -C '${REMOTE_DIR}' config maps 2>/dev/null || true; fi"
else
  echo "[DRY-RUN] Would snapshot ${REMOTE_DIR}/{config,maps} on ${HOST} before rsync"
fi

echo "=== Syncing KarV2-Autonomous to ${HOST}:${REMOTE_DIR} ==="
# Protected target state is copied separately below with --ignore-existing.
rsync "${RSYNC_OPTS[@]}" \
  --exclude '.git/' \
  --exclude 'artifacts/' \
  --exclude 'tmp/' \
  --exclude '**/.pytest_cache/' \
  --exclude 'ros_ws/build/' \
  --exclude 'ros_ws/install/' \
  --exclude 'ros_ws/log/' \
  --exclude 'ros_ws/src/sllidar_ros2/' \
  --exclude 'firmware/build/' \
  --exclude 'firmware/managed_components/' \
  --exclude 'firmware/components/micro_ros_espidf_component/' \
  --exclude 'firmware/sdkconfig' \
  --exclude 'firmware/components/micro_ros_espidf_component/micro_ros_*' \
  --exclude 'firmware/components/micro_ros_espidf_component/libmicroros.a' \
  --exclude 'firmware/components/micro_ros_espidf_component/include/' \
  --exclude 'config/' \
  --exclude 'maps/' \
  --exclude '*.local.*' \
  --exclude '.venv/' \
  --exclude '**/__pycache__/' \
  "${REPO_ROOT}/" "${HOST}:${REMOTE_DIR}/"

echo "=== Filling only missing protected config/map files on ${HOST} ==="
rsync "${RSYNC_OPTS[@]}" \
  --ignore-existing \
  --exclude 'backups/' \
  --exclude 'local/' \
  --exclude '**/__pycache__/' \
  "${REPO_ROOT}/config/" "${HOST}:${REMOTE_DIR}/config/"
rsync "${RSYNC_OPTS[@]}" \
  --ignore-existing \
  "${REPO_ROOT}/maps/" "${HOST}:${REMOTE_DIR}/maps/"

if [[ "$SYNC_PROFILE" -eq 1 ]]; then
  echo "=== Updating canonical robot profile on ${HOST} (protected backup already created) ==="
  rsync "${RSYNC_OPTS[@]}" \
    "${REPO_ROOT}/config/robot_profile.yaml" "${HOST}:${REMOTE_DIR}/config/robot_profile.yaml"
  echo "=== Verifying deployed robot profile identity ==="
  LOCAL_PROFILE_SHA="$(sha256sum "${REPO_ROOT}/config/robot_profile.yaml" | awk '{print $1}')"
  REMOTE_PROFILE_SHA="$(ssh -o ConnectTimeout=8 "$HOST" "sha256sum '${REMOTE_DIR}/config/robot_profile.yaml'" | awk '{print $1}')"
  echo "local : ${LOCAL_PROFILE_SHA}"
  echo "remote: ${REMOTE_PROFILE_SHA}"
  if [[ "${LOCAL_PROFILE_SHA}" != "${REMOTE_PROFILE_SHA}" ]]; then
    echo "ERROR: deployed robot profile SHA-256 does not match local profile." >&2
    exit 1
  fi
else
  echo "Canonical robot profile was preserved on ${HOST}; pass --sync-profile after reviewing the backup to deploy the current profile."
fi

echo "Deploy complete; existing remote config, maps, calibration, and recovery backups were preserved. On Pi run: cd ${REMOTE_DIR} && ./scripts/build_all.sh --mode ros && ./scripts/doctor.sh"
