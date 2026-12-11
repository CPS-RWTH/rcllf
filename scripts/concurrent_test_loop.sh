#!/bin/bash
# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
#
# Run one test binary as L concurrent loops of N runs each (one ROS domain),
# keep the log of every failing run, and print fail / abort counts.
# Usage: scripts/concurrent_test_loop.sh <binary> <loops> <runs> <out_dir> [preload.so]
# An abort is a run killed by a signal or with a sanitizer report.

set -u
bin="$1"; loops="$2"; runs="$3"; out="$4"; preload="${5:-}"
mkdir -p "$out"
name=$(basename "$bin")
loop() {
  local l="$1" i rc log
  for i in $(seq 1 "$runs"); do
    log="$out/${name}_l${l}_r${i}.log"
    if [ -n "$preload" ]; then
      LD_PRELOAD="$preload" timeout --kill-after=5 180 "$bin" >"$log" 2>&1
    else
      timeout --kill-after=5 180 "$bin" >"$log" 2>&1
    fi
    rc=$?
    if [ "$rc" -eq 0 ] && ! grep -q "Sanitizer" "$log"; then
      rm -f "$log"
    else
      echo "$rc" >"$log.rc"
    fi
  done
}
for l in $(seq 1 "$loops"); do loop "$l" & done
wait
total=$((loops * runs))
fails=$(find "$out" -name "${name}_*.log.rc" | wc -l)
aborts=0
for f in $(find "$out" -name "${name}_*.log.rc"); do
  rc=$(cat "$f")
  if [ "$rc" -gt 128 ] || grep -q "Sanitizer\|double free\|munmap_chunk\|corruption" "${f%.rc}"; then
    aborts=$((aborts + 1))
  fi
done
echo "$name: $fails/$total failed, $aborts/$total aborted (logs in $out)"
