#!/usr/bin/env bash
set -euo pipefail
{
    cd "$(dirname "$0")/.."
    test "$(pwd -P)" = "$(git rev-parse --show-toplevel)"
    test "$#" = 3 || { test "$#" = 4 && test "$4" = resume && test "$1" = run; }
    [[ "$2" =~ ^(grip|full)$ && "$3" =~ ^(short|long)[01]$ ]]
    source scripts/gpu-env.sh
    export PYTHONDONTWRITEBYTECODE=1
    export TMPDIR="$PWD/.local/cxcloth" MUJOCO_GL=disable MUJOCO_LOG_FILE="$PWD/.local/cxcloth/MUJOCO_LOG.TXT"
    case "$1" in
        audit)
            export CUDA_VISIBLE_DEVICES=""
            taskset -c 22 python -m robot.storage --gb 0.8 taskset -c 24,26 "$GPU_PYTHON" -B -s -m cx.garment_load "$@"
            ;;
        run)
            nvidia-smi --query-gpu=name,temperature.gpu,memory.free,utilization.gpu --format=csv
            nvidia-smi --query-compute-apps=pid,process_name,used_gpu_memory --format=csv
            name=g$3$2
            if [[ "$#" = 4 ]]; then name=${name}r; fi
            log=.local/cx01/jobs/cxdual01-$name-$(date -u +%Y%m%dT%H%M%S)-$$.log
            test ! -e "$log"
            taskset -c 22 python -m robot.storage --gb 3.5 taskset -c 24,26 "$GPU_PYTHON" -B -s -m cx.garment_load "$@" 2>&1 | tee "$log"
            ;;
        *) exit 2 ;;
    esac
    exit 0
}
