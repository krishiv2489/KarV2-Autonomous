#!/usr/bin/env bash
set -eo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
python3 -c 'from karv2_gazebo.isolation import check_isolation; check_isolation()'
log=$(mktemp)
# Background shell jobs inherit ignored SIGINT. Restore terminal semantics for launch.
setsid env --default-signal=INT,QUIT ros2 launch karv2_gazebo harmonic.launch.py >"$log" 2>&1 &
pid=$!
cleanup() {
  result=$?
  # Launch forwards this signal to each child. Do not signal them twice.
  kill -INT "$pid" 2>/dev/null || true
  for attempt in {1..100}; do
    kill -0 "$pid" 2>/dev/null || break
    sleep .1
  done
  if kill -0 "$pid" 2>/dev/null; then
    kill -TERM -- "-$pid" 2>/dev/null || true
    result=1
  fi
  wait "$pid" || true
  tail -160 "$log"
  if grep -Eq 'Traceback \(most recent call last\)|process has died|\[ERROR\]' "$log" ||
     ! grep -Eq 'gazebo_mcu-.*process has finished cleanly' "$log"; then
    echo "Simulation shutdown or launch failed"
    result=1
  fi
  rm -f "$log"
  exit "$result"
}
trap cleanup EXIT
timeout 140 python3 -u "$root/scripts/check_harmonic.py"
