#!/usr/bin/env bash
# Optional mechanical models. Use the project interpreter and caches only.
set -euo pipefail
cd "$(dirname "$0")/.."
source scripts/gpu-env.sh
if [[ ! -x "$UV_BIN" ]]; then
  python -m robot.storage --gb .25 python -m pip install --no-cache-dir --target .local/bootstrap \
    --only-binary=:all: --no-deps --require-hashes -r accelerated/bootstrap.lock
fi
CAD_PYTHON="$PWD/.local/cad/bin/python"
if [[ ! -x "$CAD_PYTHON" ]]; then
  python -m robot.storage --gb .6 "$UV_BIN" python install 3.12.16 --no-bin
  python -m robot.storage --gb .1 "$UV_BIN" venv --managed-python --python 3.12.16 .local/cad
fi
if [[ ${1:-} == --lock ]]; then
  python -m robot.storage --gb 1.5 "$UV_BIN" pip compile --python "$CAD_PYTHON" --only-binary :all: \
    --no-header --generate-hashes hardware/cad/requirements.in -o hardware/cad/requirements.lock
fi
python -m robot.storage --gb 4 "$UV_BIN" pip install --python "$CAD_PYTHON" --only-binary :all: \
  --require-hashes -r hardware/cad/requirements.lock
"$UV_BIN" pip check --python "$CAD_PYTHON"
"$CAD_PYTHON" -c 'import cadquery; print("CadQuery", cadquery.__version__)'
