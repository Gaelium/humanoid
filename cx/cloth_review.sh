#!/usr/bin/env bash
# Read back the original numerical measurements and replay every frame with CUDA hidden.
set -euo pipefail
{
    cd "$(dirname "$0")/.."
    test "$(pwd -P)" = "$(git rev-parse --show-toplevel)"
    test "$#" = 2
    [[ "$1" =~ ^physics-[0-9a-f]{32}$ && "$2" =~ ^[0-9a-f]{32}\.jsonl$ ]]
    source scripts/gpu-env.sh
    export CUDA_VISIBLE_DEVICES="" PYTHONDONTWRITEBYTECODE=1
    export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1
    export TMPDIR="$PWD/.local/cxcloth" MUJOCO_GL=disable MUJOCO_LOG_FILE="$PWD/.local/cxcloth/MUJOCO_LOG.TXT"
    taskset -c 22 python -B -s -m robot.storage --gb .8 \
        taskset -c 24,26 "$GPU_PYTHON" -B -s -m cx.cloth_review "$@"
    exit 0
}
