#!/usr/bin/env bash
# Optional nested-dissection permutation for the reinforcement experiments.
set -euo pipefail
cd "$(dirname "$0")/.."
source scripts/gpu-env.sh
if [[ ! -x .local/fea/bin/python ]]; then
  bash scripts/fea-setup.sh
fi
PY="$PWD/.local/fea-order/bin/python"
if [[ ! -x "$PY" ]]; then
  python -m robot.storage --gb .1 "$UV_BIN" venv --managed-python --python 3.12.16 .local/fea-order
fi
if [[ ${1:-} == --lock ]]; then
  python -m robot.storage --gb .3 "$UV_BIN" pip compile --python "$PY" --only-binary :all: \
    --no-header --generate-hashes hardware/fea/order.in -o hardware/fea/order.lock
fi
python -m robot.storage --gb 1 "$UV_BIN" pip install --python "$PY" --only-binary :all: \
  --require-hashes -r hardware/fea/order.lock
"$UV_BIN" pip check --python "$PY"
"$PY" -c 'import gmsh,scipy,numpy,pymetis; print(gmsh.__version__,scipy.__version__,numpy.__version__,pymetis.version)'
