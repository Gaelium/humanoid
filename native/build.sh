#!/usr/bin/env bash
# Builds rig/kernel.c for this machine into .local/native/kernel.so. simq runs it inside every exported
# commit; run it once by hand in a worktree and after every change of rig/kernel.c.
# A failed build is reported but is not an error unless --strict is given: without the file rig/kernel.py
# runs the Python reference and says so in its name.
set -uo pipefail
cd "$(dirname "$0")/.."

find_include() {
    local p
    for p in "${PYTHON:-}" .venv/bin/python ../venv/bin/python ../../../venv/bin/python python3; do
        [ -n "$p" ] && "$p" -s -c 'import mujoco; print(mujoco.__path__[0] + "/include")' 2> /dev/null && return 0
    done
    echo "native/build.sh: no Python with mujoco found, set PYTHON" >&2
    return 1
}

build() {
    local include sum flags out=.local/native
    include="$(find_include)" || return 1
    sum=$(sha256sum rig/kernel.c)
    # No contraction to fused multiply-add and no pow(x, 2) -> x * x: both change the last bit.
    flags="-std=c11 -O2 -fPIC -shared -ffp-contract=off -fno-fast-math -fno-builtin-pow -Wall -Wextra -Werror"
    mkdir -p $out
    ${CC:-cc} $flags -DKERNEL_SOURCE="\"${sum%% *}\"" -I"$include" rig/kernel.c -o $out/kernel.$$ -lm &&
        mv $out/kernel.$$ $out/kernel.so
}

build && exit 0
echo "native/build.sh: rig/kernel.c was not built" >&2
[ "${1:-}" = --strict ] && exit 1
exit 0
