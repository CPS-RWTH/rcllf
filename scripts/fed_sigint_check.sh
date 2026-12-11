#!/bin/bash
# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
#
# SIGINT check for a federated launch. Starts the generated
# federated launch file in its own process group, lets it run, sends SIGINT
# to that whole group (what Ctrl-C in a terminal does) and reports the exit
# code of every process from ros2 launch's own log lines.
#
# Usage (inside the dev container, workspace built):
#   scripts/fed_sigint_check.sh <coordinator_pkg> <launch_file> <runs> <outdir> [run_seconds [pattern]]
# With a pattern, SIGINT goes out run_seconds after the pattern first shows
# up in the launch log (e.g. mid-goal for an example that stops itself),
# otherwise run_seconds after the launch started. A run whose pattern never
# shows up within 60 s is reported and counts as not clean.
# Prints one line per run: "run <i>: launch=<rc> <name>=<code> ...", and
# "RESULT <ok>/<runs> clean" at the end. A process counts as clean when
# ros2 launch logs "process has finished cleanly" for it.

pkg="$1"; launch_file="$2"; runs="$3"; outdir="$4"; run_s="${5:-8}"; pattern="${6:-}"
mkdir -p "$outdir"
source /opt/ros/jazzy/setup.bash
source /workspace/packages/install/setup.bash
set -u
# One RTI port per ROS domain, so parallel runs on one host do not collide.
export RTI_PORT="${RTI_PORT:-$((15100 + ${ROS_DOMAIN_ID:-0}))}"

ok=0
for i in $(seq 1 "$runs"); do
  log="$outdir/run_$i.log"
  setsid ros2 launch "$pkg" "$launch_file" > "$log" 2>&1 &
  lpid=$!
  seen=1
  if [ -n "$pattern" ]; then
    seen=0
    for _ in $(seq 1 600); do
      if grep -q -- "$pattern" "$log"; then seen=1; break; fi
      sleep 0.1
    done
    [ "$seen" -eq 1 ] || echo "run $i: pattern '$pattern' not seen in 60 s" | tee -a "$log"
  fi
  sleep "$run_s"
  # A run counts only if the launch was still alive to receive the SIGINT.
  # The group can outlive the launch, so check the launch itself (a zombie
  # has ended too) before the group SIGINT.
  sent=0
  lstate=$(awk '{print $3}' "/proc/$lpid/stat" 2>/dev/null)
  if [ -n "$lstate" ] && [ "$lstate" != "Z" ] && kill -INT -- "-$lpid" 2>/dev/null; then
    sent=1
  else
    echo "run $i: launch had ended before the SIGINT, not counted" | tee -a "$log"
  fi
  # Wait up to 30 s for the launch to end, then kill the group.
  for _ in $(seq 1 60); do
    kill -0 "$lpid" 2>/dev/null || break
    sleep 0.5
  done
  if kill -0 "$lpid" 2>/dev/null; then
    echo "run $i: launch still alive after 30 s, SIGKILL to group" | tee -a "$log"
    kill -KILL -- "-$lpid" 2>/dev/null
  fi
  wait "$lpid"; lrc=$?
  codes=$(python3 - "$log" <<'EOF'
import re, sys
out = []
for line in open(sys.argv[1], errors="replace"):
    m = re.search(r"\[INFO\] \[([^\]]+)\]: process has finished cleanly", line)
    if m:
        out.append(f"{m.group(1)}=0")
        continue
    m = re.search(r"\[ERROR\] \[([^\]]+)\]: process has died \[pid \d+, exit code (-?\d+)", line)
    if m:
        out.append(f"{m.group(1)}={m.group(2)}")
print(" ".join(out))
EOF
)
  n_procs=$(echo "$codes" | wc -w)
  n_clean=$(echo "$codes" | tr ' ' '\n' | grep -c '=0$')
  echo "run $i: launch=$lrc $codes"
  if [ "$seen" -eq 1 ] && [ "$sent" -eq 1 ] && [ "$lrc" -eq 0 ] && [ "$n_procs" -gt 0 ] && [ "$n_procs" -eq "$n_clean" ]; then
    ok=$((ok + 1))
  fi
done
echo "RESULT $ok/$runs clean"
