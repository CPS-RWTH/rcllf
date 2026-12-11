#!/bin/bash
# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
#
# Checks repeated bna_example runs. For every run_<i>.log in
# <outdir> it compares the BNA trace with the expected stream
# (lf_eval.bna.schedule), replays the run's own corpus through bna_replay and
# compares the replayed outputs with the trace, and hashes the normalised
# outcome stream. The runs agree when every run prints AGREE and all hashes
# are equal.
#
# Usage (inside the dev container, workspace built):
#   scripts/fed_sigint_check.sh <pkg> <launch_file> 10 <outdir> 3 '"ev":"params"'
#   scripts/bna_runs_check.sh <outdir> [--drop N]
# Prints "run <i>: <AGREE or first difference> <sha256 of the outcomes>" and
# "RESULT <agree>/<runs> agree, <n> distinct outcome streams" at the end.

outdir="$1"; shift
root="$(cd "$(dirname "$0")/.." && pwd)"
replay="$root/packages/install/rcllf_message_filters/lib/rcllf_message_filters/bna_replay"
export PYTHONPATH="$root/tools/lf_eval${PYTHONPATH:+:$PYTHONPATH}"
set -u

runs=0; agree=0
for log in $(ls "$outdir"/run_*.log | sort -V); do
  i="${log##*/run_}"; i="${i%.log}"
  runs=$((runs + 1))
  python3 -m lf_eval.bna.schedule "$log" "$@" --corpus "$outdir/corpus_$i.jsonl" \
    --outcomes "$outdir/outcomes_$i.jsonl" > /dev/null
  "$replay" --corpus "$outdir/corpus_$i.jsonl" > "$outdir/replayed_$i.jsonl" 2> "$outdir/replay_$i.err"
  rrc=$?
  verdict=$(python3 -m lf_eval.bna.schedule "$log" "$@" --replayed "$outdir/replayed_$i.jsonl")
  [ "$rrc" -eq 0 ] || verdict="bna_replay exit $rrc: $(head -1 "$outdir/replay_$i.err")"
  [ "$verdict" = "AGREE" ] && agree=$((agree + 1))
  echo "run $i: $verdict $(sha256sum < "$outdir/outcomes_$i.jsonl" | cut -c1-16)"
done
distinct=$(sha256sum "$outdir"/outcomes_*.jsonl | cut -d" " -f1 | sort -u | wc -l)
echo "RESULT $agree/$runs agree, $distinct distinct outcome streams"
