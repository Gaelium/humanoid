#!/usr/bin/env bash
# Optional runtime. One process owns the CUDA context and reservation.
set -euo pipefail
cd "$(dirname "$0")/.."
source scripts/gpu-env.sh
if [[ -f /usr/share/glvnd/egl_vendor.d/10_nvidia.json && -c /dev/nvidia0 ]]; then
  export __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
fi
export PYOPENGL_PLATFORM=egl
if [[ ! -x "$GPU_PYTHON" ]]; then
  echo 'Run bash scripts/gpu-setup.sh first.' >&2
  exit 1
fi
exec flock -n .local/accelerator.lock "$GPU_PYTHON" -u -m robot.run "$@"
