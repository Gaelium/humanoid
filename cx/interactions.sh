#!/usr/bin/env bash
set -euo pipefail
{
    cd "$(dirname "$0")/.."
    test "$(pwd -P)" = "$(git rev-parse --show-toplevel)"
    test "$#" = 3
    [[ "$1" = view && "$2" =~ ^[0-3]$ || "$1" = watch && "$2" =~ ^(0|1|9|10)$ ]]
    [[ "$3" =~ ^[xy]$ ]]
    source .local/cx-env.sh
    test "$CUDA_VISIBLE_DEVICES" = ""
    taskset -c 22 python -B -m robot.storage --gb .8 taskset -c 24,26 python -B -s -m cx.interactions cross"$1$2$3"
    exit 0
}
