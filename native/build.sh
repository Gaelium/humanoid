#!/usr/bin/env bash
# Builds rig/kernel.c and rig/planner.c for this machine into .local/native. simq runs it inside every exported
# commit; run it once by hand in a worktree and after every change of one of the two.
# A failed build is reported but is not an error unless --strict is given: without the files rig/kernel.py and
# rig/planner.py leave the Python references in place and say so.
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

build() {   # name, further flags
    local sum flags out=.local/native
    sum=$(sha256sum "rig/$1.c")
    # No contraction to fused multiply-add and no pow(x, 2) -> x * x: both change the last bit.
    flags="-std=c11 -O2 -fPIC -shared -ffp-contract=off -fno-fast-math -fno-builtin-pow -Wall -Wextra -Werror"
    mkdir -p $out
    ${CC:-cc} $flags -DKERNEL_SOURCE="\"${sum%% *}\"" "${@:2}" -I"$include" "rig/$1.c" -o "$out/$1.$$" -lm &&
        mv "$out/$1.$$" "$out/$1.so"
}

failed=0
include="$(find_include)" || failed=1
if [ $failed = 0 ]; then
    build kernel || { echo "native/build.sh: rig/kernel.c was not built" >&2; failed=1; }
    # Fused multiply-add only where rig/planner.c asks for it by name.
    build planner -mfma || { echo "native/build.sh: rig/planner.c was not built" >&2; failed=1; }
fi
[ "${1:-}" = --strict ] && exit $failed
exit 0
