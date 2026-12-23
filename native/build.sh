#!/usr/bin/env bash
# Builds rig/kernel.c, rig/planner.c and rig/contacts.c for this machine into .local/native/<MuJoCo version>. simq runs it inside
# every exported commit; run it once by hand in a worktree and after every change of one of the three.
#
#     bash native/build.sh [--strict] [kernel] [planner] [contacts]
#
# A failed build is reported but is not an error unless --strict is given: without the files rig/kernel.py, rig/planner.py and
# score/grazes.py leave the Python references in place and say so. PYTHON=... builds for another interpreter's MuJoCo.
set -uo pipefail
cd "$(dirname "$0")/.."

find_mujoco() {
    local p
    for p in "${PYTHON:-}" .venv/bin/python ../venv/bin/python ../../../venv/bin/python python3; do
        [ -n "$p" ] && "$p" -s -B -c 'import mujoco; print(mujoco.__version__, mujoco.__path__[0] + "/include")' 2> /dev/null && return 0
    done
    echo "native/build.sh: no Python with mujoco found, set PYTHON" >&2
    return 1
}

build() {   # name, further flags
    local sum flags out=.local/native/$version
    sum=$(cat rig/fatal.h "rig/$1.c" | sha256sum)
    # No contraction to fused multiply-add and no pow(x, 2) -> x * x: both change the last bit.
    flags="-std=c11 -O2 -fPIC -shared -ffp-contract=off -fno-fast-math -fno-builtin-pow -Wall -Wextra -Werror"
    mkdir -p $out
    ${CC:-cc} $flags -DKERNEL_SOURCE="\"${sum%% *}\"" "${@:2}" -I"$include" "rig/$1.c" -o "$out/$1.$$" -lm &&
        mv "$out/$1.$$" "$out/$1.so"
}

strict=0 failed=0 names=()
for a in "$@"; do
    if [ "$a" = --strict ]; then strict=1; else names+=("$a"); fi
done
[ ${#names[@]} = 0 ] && names=(kernel planner contacts)
found="$(find_mujoco)" || failed=1
if [ $failed = 0 ]; then
    version="${found%% *}" include="${found#* }"
    for name in "${names[@]}"; do
        flags=()
        [ "$name" = planner ] && flags=(-mfma)          # fused multiply-add only where rig/planner.c asks for it by name
        build "$name" "${flags[@]}" || { echo "native/build.sh: rig/$name.c was not built" >&2; failed=1; }
    done
fi
[ $strict = 1 ] && exit $failed
exit 0
