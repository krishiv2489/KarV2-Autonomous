#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
export PYTHONPATH=. PYTHONDONTWRITEBYTECODE=1
for script in dist/*.js; do node --check "$script"; done
node tests/navigation.cjs
node tests/analysis.cjs
python3 tests/capture.py | node tests/odom.cjs
python3 -m unittest discover -s tests -v
