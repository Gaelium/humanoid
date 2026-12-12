# Source at the repository root. Nothing here requires changing a login profile.
source scripts/env.sh
export UV_CACHE_DIR="$PWD/.local/cache/uv" UV_PYTHON_INSTALL_DIR="$PWD/.local/python"
export UV_PYTHON_BIN_DIR="$PWD/.local/tools/bin" UV_TOOL_DIR="$PWD/.local/tools"
export UV_NO_CONFIG=1 UV_NO_MODIFY_PATH=1 UV_NO_PROGRESS=1
export XDG_DATA_HOME="$PWD/.local/share" XDG_STATE_HOME="$PWD/.local/state"
export CUDA_CACHE_PATH="$PWD/.local/cache/cuda" CUDA_CACHE_MAXSIZE=536870912
export WARP_CACHE_PATH="$PWD/.local/cache/warp" NUMBA_CACHE_DIR="$PWD/.local/cache/numba"
export __GL_SHADER_DISK_CACHE_PATH="$PWD/.local/cache/nv-shader"
export GPU_PYTHON="$PWD/.local/gpu/bin/python" UV_BIN="$PWD/.local/bootstrap/bin/uv"
mkdir -p "$CUDA_CACHE_PATH" "$WARP_CACHE_PATH" "$__GL_SHADER_DISK_CACHE_PATH"
