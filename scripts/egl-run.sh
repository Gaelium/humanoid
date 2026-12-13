#!/usr/bin/env bash
# CPU physics with either locked MuJoCo and monitored offscreen NVIDIA graphics.
set -euo pipefail
cd "$(dirname "$0")/.."
source scripts/gpu-env.sh
export __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
export PYOPENGL_PLATFORM=egl
engine=python
if [[ ${1:-} == --isolated ]]; then
  engine="$GPU_PYTHON"
  shift
fi
exec flock -n .local/graphics.lock "$engine" -u -m robot.run batch "$@" --capture --nvidia
