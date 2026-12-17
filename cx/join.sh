#!/usr/bin/env bash
set -euo pipefail
{
    cd "$(dirname "$0")/.."
    test "$(pwd -P)" = "$(git rev-parse --show-toplevel)"
    test "$#" = 2
    [[ "$1" =~ ^[0-7]$ && "$2" =~ ^[ksiumf]$ ]]
    source .local/cx-env.sh
    test "$CUDA_VISIBLE_DEVICES" = ""
    taskset -c 22 python -B -m robot.storage --gb .8 taskset -c 24,26 python -B -s -m cx.join join"$1$2"
    exit 0
}
