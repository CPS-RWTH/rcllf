#!/bin/bash
# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
#
# Does `after 0` cause stale-data reads?
#
# Runs pubsub_example through the lfc path twice, once with `--after-delay 0`
# and once with the CLI default `1 msec`, and records what the subscriber
# actually received. The example's payload carries a monotonic counter
# (temp = 20 + count), so staleness is readable straight from the log: compare
# each "I heard: temp=Y" against the most recent "Publishing: temp=X".
#
# The point is NOT reaction ordering. LF orders reactions by the dependency
# graph, so a downstream reaction cannot precede its upstream one. The LF port
# carries `stub_t`, a pure trigger; the payload travels over DDS, and the
# `after` delay is the physical-time slack the subscriber's take is granted.
# This measures that slack, not the ordering.
#
# Run inside the dev container:
#   docker compose run --rm -e ENTRYPOINT_SKIP_BUILD=1 dev \
#     bash -lc /workspace/scripts/after_delay_staleness.sh
#
# Then analyse with:
#   python3 scripts/after_delay_staleness.py

set -e

source /opt/ros/jazzy/setup.bash
WORKSPACE="${WORKSPACE:-/workspace}"
cd "$WORKSPACE/packages"

RUN_SECONDS="${RUN_SECONDS:-20}"
OUT_DIR="$WORKSPACE/output/experiments"
mkdir -p "$OUT_DIR"

echo "==> baseline build"
colcon build --symlink-install > /dev/null 2>&1
source install/setup.bash
colcon lf-analyze --package pubsub_example > /dev/null 2>&1

run_case() {
    local delay="$1" tag="$2"
    echo "==> case '$tag' (--after-delay '$delay')"
    colcon lf-generate \
        --system-json lf-analysis/pubsub_example/bringup/system.json \
        --after-delay "$delay" > /dev/null 2>&1
    echo "--- emitted connection:"
    grep -F -- "->" lf-analysis/pubsub_example/bringup/lf/Bringup.lf | tail -1
    colcon build --packages-select lf_generated_bringup > /dev/null 2>&1
    source install/setup.bash
    SYSTEM_JSON="$WORKSPACE/packages/lf-analysis/pubsub_example/bringup/system.json" \
        timeout "$RUN_SECONDS" ros2 launch lf_generated_bringup lf_bringup.launch.py \
        > "$OUT_DIR/issue42_${tag}.log" 2>&1 || true
    echo "--- $(wc -l < "$OUT_DIR/issue42_${tag}.log") log lines -> $OUT_DIR/issue42_${tag}.log"
}

run_case "0" "after0"
run_case "1 msec" "after1msec"
echo "==> done; analyse with scripts/after_delay_staleness.py"
