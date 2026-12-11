#!/bin/bash
# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
#
# Repeated runs of action_example's cancel launch with the output
# check of scripts/check_action_cancel.py on every run log.
#
# Usage (inside the dev container, workspace built):
#   scripts/action_cancel_runs.sh <pkg> <launch_file> <runs> <outdir>
# e.g. action_example cancel.launch.py (stock), lf_generated_action_example_cancel
# lf_cancel.launch.py (single-process) or lf_generated_action_example_cancel_federated
# lf_cancel_federated.launch.py (one federate per node).
# Each run starts the launch in its own process group, waits up to 60 s for
# the client's "Result:" line, then sends SIGINT to that group (Ctrl-C) and
# SIGKILL after 30 s more. Run logs land in <outdir>/run_<i>.log.
# DONE_PATTERN (grep regex) overrides the line that ends a run, and
# CHECK=0 skips check_action_cancel.py (for concurrent.launch.py).

pkg="$1"; launch_file="$2"; runs="$3"; outdir="$4"
mkdir -p "$outdir"
source /opt/ros/jazzy/setup.bash
source /workspace/packages/install/setup.bash
set -u
# One RTI port per ROS domain, so parallel runs on one host do not collide.
export RTI_PORT="${RTI_PORT:-$((15100 + ${ROS_DOMAIN_ID:-0}))}"
here="$(cd "$(dirname "$0")" && pwd)"

logs=()
for i in $(seq 1 "$runs"); do
  log="$outdir/run_$i.log"
  setsid ros2 launch "$pkg" "$launch_file" > "$log" 2>&1 &
  lpid=$!
  for _ in $(seq 1 600); do
    grep -q "${DONE_PATTERN:-cancel_client\]: Result:}" "$log" && break
    kill -0 "$lpid" 2>/dev/null || break
    sleep 0.1
  done
  sleep 1
  kill -INT -- "-$lpid" 2>/dev/null
  for _ in $(seq 1 60); do
    kill -0 "$lpid" 2>/dev/null || break
    sleep 0.5
  done
  if kill -0 "$lpid" 2>/dev/null; then
    echo "run $i: launch still alive after 30 s, SIGKILL to group" | tee -a "$log"
    kill -KILL -- "-$lpid" 2>/dev/null
  fi
  wait "$lpid" 2>/dev/null
  logs+=("$log")
done
if [ "${CHECK:-1}" != 0 ]; then
  python3 "$here/check_action_cancel.py" "${logs[@]}"
fi
