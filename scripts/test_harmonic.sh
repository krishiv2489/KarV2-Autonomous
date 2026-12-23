#!/usr/bin/env bash
set -eo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
python3 -c 'from karv2_gazebo.isolation import check_isolation; check_isolation()'
log=$(mktemp)
setsid ros2 launch karv2_gazebo harmonic.launch.py >"$log" 2>&1 &
pid=$!
cleanup() {
  kill -INT -- "-$pid" 2>/dev/null || true
  sleep 2
  kill -TERM -- "-$pid" 2>/dev/null || true
  tail -160 "$log"
  rm -f "$log"
}
trap cleanup EXIT
timeout 140 python3 -u "$root/scripts/check_harmonic.py"
