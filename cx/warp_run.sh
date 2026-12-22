#!/usr/bin/env bash
set -euo pipefail
{
    cd "$(dirname "$0")/.."
    test "$(pwd -P)" = "$(git rev-parse --show-toplevel)"
    test "$#" = 2
    [[ "$1" =~ ^probe-[0-9a-f]{32}$ && "$2" =~ ^(release|routes|boxes|batch|mug|dense|watch|sweep|place|mountpair|order|stemboth|stemitem|lag|lagblock|lagspoon|lagbar|lagdescentboth|lagdescentitem|skew|patch|timing|top|corridor|push|pulse-(cup|block)|view-(short|long)[01])$ ]]
    source scripts/gpu-env.sh
    export PYTHONDONTWRITEBYTECODE=1 MUJOCO_GL=disable TMPDIR="$PWD/.local/cxjobs"
    export MUJOCO_LOG_FILE="$PWD/.local/cxjobs/MUJOCO_LOG.TXT"
    nvidia-smi --query-gpu=name,temperature.gpu,memory.free --format=csv
    nvidia-smi --query-compute-apps=pid,process_name,used_gpu_memory --format=csv
    gb=1.5
    if [[ "$2" == view-* || "$2" == mountpair ]]; then gb=3.5; fi
    taskset -c 22 python -B -s -m robot.storage --gb "$gb" taskset -c 24,26 "$GPU_PYTHON" -B -s -m cx.warp_run "$@"
    exit 0
}
