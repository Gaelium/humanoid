#!/usr/bin/env bash
# Keep the cxpace01 registration and signatures intact. One study, one worker.
set -euo pipefail
{
cd "$(dirname "$0")/.."
test "$(pwd -P)" = "$(git rev-parse --show-toplevel)"
test "$#" -ge 1
source scripts/gpu-env.sh
export PYTHONDONTWRITEBYTECODE=1
export TMPDIR="$PWD/.local/cxcloth" MUJOCO_GL=disable MUJOCO_LOG_FILE="$PWD/.local/cxcloth/MUJOCO_LOG.TXT"
mkdir -p .local/cx01/jobs
case "$1" in
    check|audit-grip|audit-full)
        export CUDA_VISIBLE_DEVICES=""
        taskset -c 22 python -m robot.storage --gb .6 taskset -c 28 nice -n 15 "$GPU_PYTHON" -B -s -m cx.garment_guard "$@"
        ;;
    cloth-garment-*|cloth-view-*)
        test "$#" = 1
        [[ "$1" =~ ^cloth-(garment-(short|long)[01]-(grip(-resume)?|full-resume)|view-(short|long)[01]-full)$ ]]
        nvidia-smi --query-gpu=name,temperature.gpu,memory.free,utilization.gpu --format=csv
        nvidia-smi --query-compute-apps=pid,process_name,used_gpu_memory --format=csv
        log=.local/cx01/jobs/gpu-$1-$(date -u +%Y%m%dT%H%M%S)-$$.log
        taskset -c 22 python -m robot.storage --gb 3.5 taskset -c 24,28 "$GPU_PYTHON" -B -s -m cx.garment_guard "$@" 2>&1 | tee "$log"
        ;;
    *) echo "Unknown garment operation" >&2; exit 2 ;;
esac
exit 0
}
