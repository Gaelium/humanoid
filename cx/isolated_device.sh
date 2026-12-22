#!/usr/bin/env bash
# Admit exactly one stage after the named real CUDA probe on this boot.
set -euo pipefail
{
    cd "$(dirname "$0")/.."
    test "$(pwd -P)" = "$(git rev-parse --show-toplevel)"
    [[ $# == 3 || $# == 4 ]]
    [[ "$1" =~ ^probe-[0-9a-f]{32}$ ]]
    [[ ( "$2" = grip && "$3" = long0 ) || ( "$2" = full && "$3" =~ ^(short|long)[01]$ ) ||
       ( "$2" = grip && "$3" = combinedlong && $# == 3 ) ||
       ( "$2" = full && "$3" = lift44 && $# == 4 ) ||
       ( "$3" =~ ^((reach|open|fric)(long|short)|(soft|wrap)short)$ && ( ( "$2" = grip && $# == 3 ) || ( "$2" = full && $# == 4 ) ) ) ]]
    if [[ $# == 4 ]]; then
        [[ "$2" = full && ( "$4" =~ ^audit-[0-9a-f]{32}$ ||
            ( "$3" =~ ^((open|fric)(long|short)|(soft|wrap)short)$ &&
              "$4" =~ ^fixed7:audit-[0-9a-f]{32}:room-[0-9a-f]{32}$ ) ) ]]
    fi
    source scripts/gpu-env.sh
    export PYTHONDONTWRITEBYTECODE=1
    export TMPDIR="$PWD/.local/cxcloth" MUJOCO_GL=disable MUJOCO_LOG_FILE="$PWD/.local/cxcloth/MUJOCO_LOG.TXT"
    nvidia-smi --query-gpu=name,driver_version,temperature.gpu,memory.total,memory.free,utilization.gpu --format=csv
    nvidia-smi --query-compute-apps=pid,process_name,used_gpu_memory --format=csv
    taskset -c 22 python -B -s -m robot.storage --gb 3.5 taskset -c 24,26 "$GPU_PYTHON" -B -s -m cx.isolated_device "$@"
    exit 0
}
