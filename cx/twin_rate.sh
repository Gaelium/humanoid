#!/usr/bin/env bash
set -euo pipefail
{
    cd "$(dirname "$0")/.."
    test "$(pwd -P)" = "$(git rev-parse --show-toplevel)"
    test "$#" = 1
    [[ "$1" =~ ^([0-9]|1[01])$ ]]
    source .local/cx-env.sh
    test "$CUDA_VISIBLE_DEVICES" = ""
    taskset -c 22 python -B -m robot.storage --gb .6 taskset -c 24,26 python -B -s -m cx.twin_rate rate"$1"
    exit 0
}
