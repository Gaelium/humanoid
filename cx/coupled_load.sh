#!/usr/bin/env bash
set -euo pipefail
{
    cd "$(dirname "$0")/.."
    test "$(pwd -P)" = "$(git rev-parse --show-toplevel)"
    test "$#" = 1
    case "$1" in shell|weave) ;; *) exit 2 ;; esac
    source scripts/gpu-env.sh
    export PYTHONDONTWRITEBYTECODE=1
    nvidia-smi --query-gpu=name,temperature.gpu,memory.free,utilization.gpu --format=csv
    nvidia-smi --query-compute-apps=pid,process_name,used_gpu_memory --format=csv
    log=.local/cx01/jobs/cxdual01-$1-$(date -u +%Y%m%dT%H%M%S)-$$.log
    test ! -e "$log"
    taskset -c 22 python -m robot.storage --gb 1.5 taskset -c 24,26 "$GPU_PYTHON" -B -s -m cx.coupled_load "$1" 2>&1 | tee "$log"
    exit 0
}
