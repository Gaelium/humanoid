#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
source scripts/gpu-env.sh
if [[ ! -x "$UV_BIN" ]]; then
  python -m robot.storage --gb .25 python -m pip install --no-cache-dir --target .local/bootstrap \
    --only-binary=:all: --no-deps --require-hashes -r accelerated/bootstrap.lock
fi
if [[ ! -x "$GPU_PYTHON" ]]; then
  python -m robot.storage --gb .6 "$UV_BIN" python install 3.12.16 --no-bin
  python -m robot.storage --gb .1 "$UV_BIN" venv --managed-python --python 3.12.16 .local/gpu
fi
if [[ ${1:-} == --lock ]]; then
  python -m robot.storage --gb 1 "$UV_BIN" pip compile --python "$GPU_PYTHON" --only-binary :all: \
    --no-header --generate-hashes accelerated/requirements.in -o accelerated/requirements.lock
fi
python -m robot.storage --gb 3 "$UV_BIN" pip install --python "$GPU_PYTHON" --only-binary :all: \
  --require-hashes -r accelerated/requirements.lock
"$UV_BIN" pip check --python "$GPU_PYTHON"
