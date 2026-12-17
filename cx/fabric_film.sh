#!/usr/bin/env bash
set -euo pipefail
{
    cd "$(dirname "$0")/.."
    test "$(pwd -P)" = "$(git rev-parse --show-toplevel)"
    test "$#" = 3
    [[ "$1" =~ ^(preview|render|decode)$ && "$2" =~ ^(grip|full)$ && "$3" =~ ^(short|long)$ ]]
    source scripts/gpu-env.sh
    name=$1$2$3
    export PYTHONDONTWRITEBYTECODE=1
    if [[ "$1" = decode ]]; then
        export CUDA_VISIBLE_DEVICES=""
        taskset -c 22 python -m robot.storage --gb .6 taskset -c 24,26 "$GPU_PYTHON" -B -s -m cx.fabric_film "$name"
    else
        nvidia-smi --query-gpu=name,temperature.gpu,memory.free,utilization.gpu --format=csv
        nvidia-smi --query-compute-apps=pid,process_name,used_gpu_memory --format=csv
        log=.local/cx01/jobs/cxdual01-$name-$(date -u +%Y%m%dT%H%M%S)-$$.log
        test ! -e "$log"
        taskset -c 22 python -m robot.storage --gb 1.5 taskset -c 24,26 "$GPU_PYTHON" -B -s -m cx.fabric_film "$name" 2>&1 | tee "$log"
    fi
    exit 0
}
