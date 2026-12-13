#!/usr/bin/env bash
# Standard CPU physics and monitored offscreen NVIDIA graphics.
set -euo pipefail
cd "$(dirname "$0")/.."
source scripts/gpu-env.sh
export __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
export PYOPENGL_PLATFORM=egl
exec flock -n .local/graphics.lock python -u -m robot.run batch "$@" --capture --nvidia
