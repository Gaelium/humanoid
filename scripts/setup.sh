#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
unset PYTHONPATH PYTHONHOME
PY=$(command -v python3.10)
"$PY" -m venv --without-pip .venv
source scripts/env.sh
if ! python -m pip --version > /dev/null 2>&1 ; then
    python -m robot.storage --gb 0.1 "$PY" -m pip install --only-binary=:all: \
      --no-deps --ignore-installed --target .venv/lib/python3.10/site-packages pip==25.2
fi
python -m robot.storage --gb 2 python -m pip install --only-binary=:all: \
  --require-hashes -r requirements.lock
python -m pip check
python -m robot.storage
