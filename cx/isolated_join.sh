#!/usr/bin/env bash
# No GPU, primary room worker or historical lease.
set -euo pipefail
{
    cd "$(dirname "$0")/.."
    test "$(pwd -P)" = "$(git rev-parse --show-toplevel)"
    test "$#" = 2
    [[ "$1" =~ ^room-[0-9a-f]{32}$ && "$2" =~ ^[a-z0-9]+$ ]]
    source .local/cx-env.sh
    test "$CUDA_VISIBLE_DEVICES" = ""
    taskset -c 22 python -B -s -m robot.storage --gb .8 \
        taskset -c 24,26 python -B -s -m cx.isolated_join "$@"
    exit 0
}
