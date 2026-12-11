#!/bin/bash
# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
#
# Oracle O2: the sync showcase under plain ROS 2 (no rcllf).
#
# 1. P1 (one row per tick per input, 50 ms apart) runs paced: the player
#    waits for all five synchronizers to match (SYNC_WAIT_MATCHED=5), then each
#    tick's pair is delivered long before the next tick, so the stock arrival
#    order equals the lf_arrival_order and every instance must equal O1.
#    This is the gate (exit 1 on any report).
# 2. U2 (input delays [75, 0] ms) runs paced with
#    SYNC_PLAYER_DELAYS=1, the player publishing each row at its arrival time
#    (tick * 50 ms plus its input's delay). No two rows share an arrival time
#    and they are at least 25 ms apart, so the stock arrival order equals the
#    lf_arrival_order and every instance must equal O1: part of the gate.
#    U1 (delays [0, 50] ms) is the contrast, no claim: two rows of different
#    inputs arrive at 50 ms, and the stock order of the two is up to the
#    transport and the executor, while rcllf delivers input 0 first.
# 3. P3 (fork/join) runs with both branch-work assignments and is recorded as
#    the contrast, no claim: under stock ROS the join's arrival order follows
#    the branch work. The script prints the join's stream per assignment and the
#    largest per-tick span of the branches' forward records (first to last row
#    of a tick, so the slow branch's 4 x 8 ms burst plus dispatch), which must
#    stay under the 50 ms tick for the tick constant.
#
# Fast DDS runs UDP-only here: a /dev/shm full of stale fastrtps_* segments
# (left by killed runs) stalls shared-memory entity creation when six
# processes start at once, and the player then never sees its subscribers.
#
# Usage (inside the dev container, workspace built and sourced):
#   scripts/sync_stock_oracle.sh <outdir> [secs per run, default 8]

set -u
outdir="$1"; secs="${2:-8}"
root="$(cd "$(dirname "$0")/.." && pwd)"
share="$(ros2 pkg prefix sync_oracle_showcase)"
o1="$share/lib/sync_oracle_showcase/sync_oracle"
corpora="$share/share/sync_oracle_showcase/corpora"
export PYTHONPATH="$root/tools/lf_eval${PYTHONPATH:+:$PYTHONPATH}"
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4 PYTHONUNBUFFERED=1
mkdir -p "$outdir"

# stock <corpus> [env...]: one paced stock run and its comparison with O1.
stock() {
  local name="$1"; shift
  env SYNC_CORPUS="$corpora/$name.yaml" SYNC_WAIT_MATCHED=5 "$@" \
    timeout --kill-after=20 -s INT "$secs" ros2 launch sync_oracle_showcase corpus.launch.py \
    > "$outdir/${name}_stock.log" 2>&1
  local args=() inst node policy queue
  for inst in exact_q1:exact:1 exact_q2:exact:2 exact_q3:exact:3 approx_q2:approx:2 approx_q3:approx:3; do
    IFS=: read -r node policy queue <<< "$inst"
    "$o1" --corpus "$corpora/$name.yaml" --policy "$policy" --queue "$queue" \
      > "$outdir/${name}_o1_$node.jsonl"
    args+=(--o1 "$node=$outdir/${name}_o1_$node.jsonl")
  done
  python3 -m lf_eval.sync_oracle --stock --corpus "$corpora/$name.yaml" \
    --log "$outdir/${name}_stock.log" "${args[@]}" | tee "$outdir/${name}_compare.txt"
  return "${PIPESTATUS[0]}"
}

stock p1; gate_p1=$?
stock u2 SYNC_PLAYER_DELAYS=1; gate_u2=$?
stock u1 SYNC_PLAYER_DELAYS=1 > /dev/null; contrast_u1=$?
gate=$(( gate_p1 || gate_u2 ))

for swap in 0 1; do
  SYNC_CORPUS="$corpora/p3.yaml" SYNC_WAIT_MATCHED=2 SYNC_WORK_SWAP=$swap \
    timeout --kill-after=20 -s INT "$secs" ros2 launch sync_oracle_showcase forkjoin.launch.py \
    > "$outdir/p3_stock_swap$swap.log" 2>&1
  python3 - "$outdir/p3_stock_swap$swap.log" "$swap" <<'EOF'
import json, re, sys
spans, events = {}, []
for line in open(sys.argv[1], encoding="utf-8", errors="replace"):
    m = re.search(r"\[(\d+\.\d+)\] \[(\w+)\]: RCLLF_SYNC (\{.*\})", line)
    if not m:
        continue
    rec = json.loads(m.group(3))
    if rec.get("ev") == "forward":
        spans.setdefault(rec["row"] // 4, []).append(float(m.group(1)))  # P3: 4 rows per tick
    elif m.group(2) == "join" and rec.get("ev") in ("signal", "drop"):
        events.append(" ".join([rec["ev"]] + ["-" if s is None else str(s["row"])
                                              for s in rec["slots"]]))
span = max((max(t) - min(t)) * 1e3 for t in spans.values()) if spans else float("nan")
print(f"P3 stock swap={sys.argv[2]}: {len(events)} join events, max per-tick forward span "
      f"{span:.1f} ms of the 50 ms tick: {'; '.join(events)}")
EOF
done | tee "$outdir/p3_contrast.txt"
echo "RESULT P1 stock vs O1: $([ "$gate_p1" = 0 ] && echo equal || echo DIFFERENT)"
echo "RESULT U2 stock vs O1: $([ "$gate_u2" = 0 ] && echo equal || echo DIFFERENT)"
echo "CONTRAST U1 stock vs O1: $([ "$contrast_u1" = 0 ] && echo equal || echo different) ($outdir/u1_compare.txt)"
exit "$gate"
