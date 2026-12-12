# Source from project root. Keep project caches and transient writes accounted.
unset PYTHONPATH PYTHONHOME
export TMPDIR="$PWD/.local/tmp" XDG_CACHE_HOME="$PWD/.local/cache"
export MPLCONFIGDIR="$PWD/.local/cache/matplotlib" PIP_DISABLE_PIP_VERSION_CHECK=1
export PIP_NO_CACHE_DIR=1 PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export MUJOCO_GL=egl MUJOCO_LOG_FILE="$PWD/.local/MUJOCO_LOG.TXT"
export PATH="$PWD/.venv/bin:$PATH"
mkdir -p "$TMPDIR" "$XDG_CACHE_HOME"
