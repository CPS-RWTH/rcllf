#!/bin/bash
# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
#
# Start the federates of one generated federation one after the other, GAP
# seconds apart, against a fresh RTI. A late federate must not make
# an early one refuse its startup peer check. Inside the dev container, after the
# federated packages are built and their workspace is sourced.
#
# Usage: scripts/fed_staggered_start.sh PKG GAP RUN OUT FEDERATE...
#   PKG       federation coordinator package, e.g.
#             lf_generated_pubsub_example_bringup_federated; federate <name>
#             starts with the launch file of package PKG_<name>
#   GAP       seconds between two federate starts
#   RUN       seconds the federation runs after the last start
#   OUT       directory for rti.log, <federate>.log and rc.txt
# Env: RTI_PORT (default 15461). The RTI binary is RTI on PATH.
# Prints one `rc <federate> <code>` line per federate (also in OUT/rc.txt).
set -u
pkg="${1:?usage: fed_staggered_start.sh PKG GAP RUN OUT FEDERATE...}"
gap="${2:?}"
run="${3:?}"
out="${4:?}"
shift 4
feds=("$@")
port="${RTI_PORT:-15461}"
mkdir -p "$out"
: > "$out/rc.txt"
timeout --kill-after=5 $((${#feds[@]} * gap + run + 60)) RTI -n "${#feds[@]}" -p "$port" \
  > "$out/rti.log" 2>&1 &
rti=$!
sleep 1
pids=()
for i in "${!feds[@]}"; do
  [ "$i" -gt 0 ] && sleep "$gap"
  f="${feds[$i]}"
  launch=$(basename "$(ls "$(ros2 pkg prefix "${pkg}_$f")/share/${pkg}_$f/launch/"*.launch.py)")
  RTI_HOST=localhost RTI_PORT="$port" timeout --kill-after=5 $((${#feds[@]} * gap + run + 30)) \
    ros2 launch "${pkg}_$f" "$launch" > "$out/$f.log" 2>&1 &
  pids+=($!)
done
sleep "$run"
# SIGINT reaches ros2 launch through timeout, which forwards it.
for p in "${pids[@]}"; do kill -INT "$p" 2>/dev/null; done
for i in "${!feds[@]}"; do
  wait "${pids[$i]}"
  echo "rc ${feds[$i]} $?" | tee -a "$out/rc.txt"
done
wait "$rti"
echo "rc RTI $?" | tee -a "$out/rc.txt"
