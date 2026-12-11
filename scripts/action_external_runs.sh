#!/bin/bash
# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
#
# A goal from a stock ROS client outside the LF system.
# Each run starts the server-only launch in its own process group, waits for
# the binding's "has no client inside the LF system" line, sends one goal with
# `ros2 action send_goal --feedback`, then sends SIGINT to the group. The
# client output lands in <outdir>/goal_<i>.log, the launch in run_<i>.log, and
# scripts/check_action_external.py checks both against the values the server
# code derives for the goal.
#
# Usage (inside the dev container, workspace built):
#   scripts/action_external_runs.sh <pkg> <launch_file> <runs> <outdir>
# e.g. lf_generated_action_example_actionserver lf_actionserver.launch.py 3 out/
# ACTION names the action (default /analyze). ActionServerNode takes no
# NodeOptions, so under lfc the launch namespace is not applied and the server
# logs "instance identity not realized".
#
# Item 6: STOP_AFTER=<k> sends SIGINT to the launch once the client printed k
# feedback samples, so the goal is still active at shutdown (use a SAMPLES
# well above k). The check then expects the goal ABORTED by the server's
# pre-shutdown callback, run in its reaction(shutdown). Callback tracing is
# on in this mode, so the run log shows that reaction.

pkg="$1"; launch_file="$2"; runs="$3"; outdir="$4"
mkdir -p "$outdir"
source /opt/ros/jazzy/setup.bash
source /workspace/packages/install/setup.bash
set -u
here="$(cd "$(dirname "$0")" && pwd)"
samples="${SAMPLES:-4}"
action="${ACTION:-/analyze}"
stop_after="${STOP_AFTER:-0}"
if [ "$stop_after" -gt 0 ]; then
  export RCLLF_TRACE_CALLBACKS=1
fi

for i in $(seq 1 "$runs"); do
  log="$outdir/run_$i.log"
  goal="$outdir/goal_$i.log"
  setsid ros2 launch "$pkg" "$launch_file" > "$log" 2>&1 &
  lpid=$!
  for _ in $(seq 1 300); do
    grep -q "has no client inside the LF system" "$log" && break
    kill -0 "$lpid" 2>/dev/null || break
    sleep 0.1
  done
  PYTHONUNBUFFERED=1 timeout --kill-after=5 60 ros2 action send_goal --feedback "$action" \
    custom_interfaces/action/Analyze "{num_samples: $samples, analysis_type: external}" \
    > "$goal" 2>&1 &
  gpid=$!
  if [ "$stop_after" -gt 0 ]; then
    for _ in $(seq 1 300); do
      [ "$(grep -c "samples_processed:" "$goal")" -ge "$stop_after" ] && break
      kill -0 "$gpid" 2>/dev/null || break
      sleep 0.1
    done
    kill -INT -- "-$lpid" 2>/dev/null
  fi
  wait "$gpid"
  echo "send_goal rc=$?" >> "$goal"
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
done
python3 "$here/check_action_external.py" --samples "$samples" --stop-after "$stop_after" \
  "$outdir"
