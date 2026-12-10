#!/usr/bin/env bash
# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
#
# Run the self-loop overload system N times and check each run.
# Usage: run_overload.sh <stock|rcllf> <runs> <seconds> <out_dir>
# PIN_CPU=<n> runs the whole launch on CPU n (taskset), so the DDS delivery
# thread competes with the node's worker for one core.
# Runs inside the dev container with the workspace overlay sourced. The
# expected output, derived by hand from the source, is one "Received: k" line
# per value k = 0 to 19, in that order, and nothing else.
set -u
variant=$1
runs=$2
seconds=$3
out=$4
expected=$(seq 0 19 | tr '\n' ' ')
pass=0
pin=()
[ -n "${PIN_CPU:-}" ] && pin=(taskset -c "$PIN_CPU")
# HOGS=<k> (with PIN_CPU) adds k busy loops on that CPU for the whole series.
hogs=()
for _ in $(seq 1 "${HOGS:-0}"); do
  taskset -c "$PIN_CPU" bash -c 'while :; do :; done' &
  hogs+=($!)
done
for i in $(seq -w 1 "$runs"); do
  log="$out/$variant/run$i.log"
  mkdir -p "$(dirname "$log")"
  if [ "$variant" = stock ]; then
    timeout --kill-after=5 -s INT "$seconds" "${pin[@]}" \
      ros2 launch self_loop_example overload.launch.py > "$log" 2>&1
  else
    timeout --kill-after=5 -s INT "$seconds" "${pin[@]}" \
      ros2 lf launch self_loop_example overload > "$log" 2>&1
  fi
  got=$(sed -n 's/.*\[self_loop_overload_node\]: Received: \([0-9]*\).*/\1/p' "$log" | tr '\n' ' ')
  if [ "$got" = "$expected" ]; then
    verdict=ok
    pass=$((pass + 1))
  else
    verdict=DIFF
  fi
  corr=$(grep -o 'rcllf corr: .*' "$log" | tail -1)
  echo "$variant run$i $verdict received: $got" | tee -a "$out/$variant/summary.txt"
  [ -n "$corr" ] && echo "  $corr" >> "$out/$variant/summary.txt"
done
[ ${#hogs[@]} -gt 0 ] && kill "${hogs[@]}"
echo "$variant: $pass of $runs runs equal 0..19 in order" | tee -a "$out/$variant/summary.txt"
