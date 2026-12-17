#!/usr/bin/env bash
set -euo pipefail
{
    cd "$(dirname "$0")/.."
    test "$(pwd -P)" = "$(git rev-parse --show-toplevel)"
    test "$#" = 3
    [[ "$1" =~ ^(view|watch)$ && "$2" =~ ^([0-9]|1[0-2])$ && "$3" =~ ^[ksiumfvr]$ ]]
    source .local/cx-env.sh
    test "$CUDA_VISIBLE_DEVICES" = ""
    taskset -c 22 python -B -m robot.storage --gb .8 taskset -c 24,26 python -B -s -m cx.join_pace "$1" "$2" "$3"
    exit 0
}
