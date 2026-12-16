#!/usr/bin/env bash
# Run only registered, supervised workloads with the installed device stack.
set -euo pipefail
# Parse the complete launcher before starting the worker. Exit in this
# block so a later edit cannot cause Bash to read a shifted file tail.
{
cd "$(dirname "$0")/.."
test "$(pwd -P)" = "$(git rev-parse --show-toplevel)"
if [[ "$#" != 1 && ( "$#" != 2 || ( "${2:-}" != --paced && "${2:-}" != --light ) ) ]]; then
    echo "Expected one registered job and optional --paced or --light" >&2
    exit 2
fi
case "$1" in
    probe|ordered|parallel|depth-smoke|depth|depth-resume|ray-smoke|ray|ray-resume|ray-cross) allowance=.8 ;;
    pair-rays-smoke|pair-rays|pair-rays-resume) allowance=.8 ;;
    still-smoke|still|still-resume|span-smoke|span|span-resume) allowance=.8 ;;
    rolling-smoke|rolling|rolling-resume) allowance=.8 ;;
    rigid|wait-auto1|wait-block1|wait-block2|wait-auto2) allowance=2.2 ;;
    motion|motion-resume|ik|ik-smoke|visibility|visibility-resume|front-smoke|front|front-resume) allowance=.8 ;;
    reach-smoke|reach|reach-resume|blind|blind-resume) allowance=.8 ;;
    case-witnesses|case-full|channel|shroud|edge) allowance=.8 ;;
    cloth-*) allowance=3.5 ;;
    *) echo "Unknown GPU workload" >&2; exit 2 ;;
esac
source scripts/gpu-env.sh
export PYOPENGL_PLATFORM=egl PYTHONDONTWRITEBYTECODE=1
export __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
nvidia-smi --query-gpu=name,driver_version,temperature.gpu,memory.total,memory.free,utilization.gpu --format=csv
nvidia-smi --query-compute-apps=pid,process_name,used_gpu_memory --format=csv
mkdir -p .local/cx01/jobs
log=.local/cx01/jobs/gpu-$1-$(date -u +%Y%m%dT%H%M%S)-$$.log
# Pin the recurring whole-project du scans too. The inner taskset still
# assigns the original two distinct monitor and simulation lanes.
taskset -c 22 python -m robot.storage --gb "$allowance" taskset -c 24,28 "$GPU_PYTHON" -B -s -m cx.device "$@" 2>&1 | tee "$log"
exit 0
}
