#!/usr/bin/env bash
# Optional unpowered bracket calculations. No system packages.
set -euo pipefail
cd "$(dirname "$0")/.."
source scripts/gpu-env.sh
if [[ ! -x "$UV_BIN" ]]; then
  python -m robot.storage --gb .25 python -m pip install --no-cache-dir --target .local/bootstrap \
    --only-binary=:all: --no-deps --require-hashes -r accelerated/bootstrap.lock
fi
PY="$PWD/.local/fea/bin/python"
if [[ ! -x "$PY" ]]; then
  python -m robot.storage --gb .6 "$UV_BIN" python install 3.12.16 --no-bin
  python -m robot.storage --gb .1 "$UV_BIN" venv --managed-python --python 3.12.16 .local/fea
fi
if [[ ${1:-} == --lock ]]; then
  python -m robot.storage --gb .3 "$UV_BIN" pip compile --python "$PY" --only-binary :all: \
    --no-header --generate-hashes hardware/fea/requirements.in -o hardware/fea/requirements.lock
fi
python -m robot.storage --gb 1 "$UV_BIN" pip install --python "$PY" --only-binary :all: \
  --require-hashes -r hardware/fea/requirements.lock
"$UV_BIN" pip check --python "$PY"
"$PY" -c 'import gmsh,scipy,numpy; print(gmsh.__version__,scipy.__version__,numpy.__version__)'
