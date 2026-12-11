#!/bin/bash
# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
#
# Run a federated program that stops on a publishing tag. Starts
# an RTI and every federate binary of a generated coordinator package, each in
# its own process group (stopped only through its own PID group). The
# correspondence_fixture corr_stop system stops itself from its last publishing
# reaction, so pass timeout_s 0. A nonzero timeout_s adds `-o <timeout_s> sec`
# (stop tag (start + timeout, 0)). FED_ROS_ARGS adds ROS arguments to every
# federate (fed_cross_reactor_stop_check.sh passes --disable-rosout-logs).
#
# Usage (inside the dev container, workspace built):
#   scripts/fed_stop_tag_check.sh <coordinator_pkg> <timeout_s> <outdir>
# Writes <outdir>/rti.log and <outdir>/<federate>.log and prints one line
# "<federate>=<exit code>" per federate.

pkg="$1"; timeout_s="$2"; outdir="$3"
mkdir -p "$outdir"
source /opt/ros/jazzy/setup.bash
source /workspace/packages/install/setup.bash
set -u
port="${RTI_PORT:-$((15300 + ${ROS_DOMAIN_ID:-0}))}"
libdir="$(ros2 pkg prefix "$pkg")/lib/$pkg"
mapfile -t feds < <(find "$libdir" -maxdepth 1 -name 'federate__*' -xtype f \
  -printf '%f\n' | sort)
[ "${#feds[@]}" -gt 0 ] || { echo "no federate binaries in $libdir"; exit 2; }

lf_args=()
[ "$timeout_s" -gt 0 ] && lf_args=(-o "$timeout_s" sec)
setsid RTI -n "${#feds[@]}" -p "$port" > "$outdir/rti.log" 2>&1 &
rti=$!
sleep 1
pids=()
for f in "${feds[@]}"; do
  name="${f#federate__}"
  share="$(ros2 pkg prefix "${pkg}_${name}")/share/${pkg}_${name}"
  SYSTEM_JSON="$share/system.json" RCLLF_EXEC_CONFIG="$share/exec_config.json" \
    setsid "$libdir/$f" -r "localhost:$port" "${lf_args[@]}" --ros-args ${FED_ROS_ARGS:-} \
    > "$outdir/$name.log" 2>&1 &
  pids+=($!)
done
for i in "${!feds[@]}"; do
  # Wait up to timeout + 60 s, then kill that federate's group.
  for _ in $(seq 1 $((2 * (timeout_s + 60)))); do
    kill -0 "${pids[$i]}" 2>/dev/null || break
    sleep 0.5
  done
  if kill -0 "${pids[$i]}" 2>/dev/null; then
    echo "${feds[$i]} still alive after $((timeout_s + 60)) s, SIGKILL to its group"
    kill -KILL -- "-${pids[$i]}" 2>/dev/null
  fi
  wait "${pids[$i]}"
  echo "${feds[$i]#federate__}=$?"
done
kill -TERM -- "-$rti" 2>/dev/null
wait "$rti" 2>/dev/null
