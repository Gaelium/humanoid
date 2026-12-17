#!/usr/bin/env bash
set -euo pipefail
{
    cd "$(dirname "$0")/.."
    test "$(pwd -P)" = "$(git rev-parse --show-toplevel)"
    test "$#" = 0
    source .local/cx-env.sh
    test "$CUDA_VISIBLE_DEVICES" = ""
    taskset -c 22 python -B -m robot.storage --gb .4 taskset -c 24,26 python -B -s -m cx.destination destination
    exit 0
}
