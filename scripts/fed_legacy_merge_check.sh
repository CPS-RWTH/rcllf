#!/bin/bash
# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
#
# A legacy edge written several times at one tag. Builds
# per-node federated correspondence_fixture and runs it <runs> times with
# -o 1 sec, the crash handler of scripts/crash_backtrace.c preloaded into every
# federate. LEGACY_CASE picks the publisher:
#   two_group (default): launch corr_legacy_two_group. Group a (one 200 ms
#     timer) and group b (three 500 ms lambda timers) all publish /corr/a, so the
#     node's merge reaction sees up to four writes at one tag.
#   one_group: launch corr_legacy_one_group. Two 200 ms lambda timers of
#     one callback group publish /corr/a, so the group writes its stub port twice
#     at every tag.
#   two_node: launch corr_legacy_two_node. Both publisher nodes above
#     publish /corr/a into corr_sub_2, so the subscriber merges two nodes'
#     writes, up to six at one tag. MODE=single only: colcon lf-generate
#     refuses this legacy fan-in across federates.
# MODE=single builds and runs the single-process program instead (one log,
# system.log) with the same -o 1 sec and the same checks.
# A run passes when both federates exit 0, the publisher logs the expected
# publish list and the subscriber receives every publish before the stop tag,
# each callback group's publishes in that group's order. Exits nonzero when any
# run fails. Logs land in
# output/experiments/z306/<tag>-r<i>/ (z319/ for one_group, z352/ for two_node).
#
# Usage (inside the dev container, from /workspace):
#   [LEGACY_CASE=one_group|two_node] [MODE=single] \
#     scripts/fed_legacy_merge_check.sh <tag> [runs]
tag="$1"; runs="${2:-1}"
case="${LEGACY_CASE:-two_group}"
mode="${MODE:-federated}"
case "$case" in
  two_group) launch=corr_legacy_two_group; out=output/experiments/z306 ;;
  one_group) launch=corr_legacy_one_group; out=output/experiments/z319 ;;
  two_node) launch=corr_legacy_two_node; out=output/experiments/z352 ;;
  *) echo "unknown LEGACY_CASE '$case'"; exit 2 ;;
esac
case "$mode" in
  federated) federate=per-node ;;
  single) federate= ;;
  *) echo "unknown MODE '$mode'"; exit 2 ;;
esac
if [ "$case" = two_node ] && [ "$mode" != single ]; then
  echo "LEGACY_CASE=two_node needs MODE=single: colcon lf-generate refuses a legacy fan-in across federates"
  exit 2
fi
cd /workspace
mkdir -p $out
source /opt/ros/jazzy/setup.bash
export MAKEFLAGS=${MAKEFLAGS:--j3}
(cd packages && colcon build --symlink-install --packages-up-to rcllf_binding \
  correspondence_fixture --parallel-workers 2 > /tmp/z306_build.log 2>&1) \
  || { tail -30 /tmp/z306_build.log; exit 1; }
source packages/install/setup.bash
LF_LAUNCH=$launch FEDERATE=$federate docker/lf_build.sh correspondence_fixture \
  > $out/$tag-build.log 2>&1 || { tail -30 $out/$tag-build.log; exit 1; }
gcc -shared -fPIC -O1 -o /tmp/z306_crash_backtrace.so scripts/crash_backtrace.c || exit 1
if [ "$mode" = single ]; then
  pkg=lf_generated_correspondence_fixture_${launch//_/}
  source packages/install/setup.bash
  share="$(ros2 pkg prefix $pkg)/share/$pkg"
  bin=$(find "$(ros2 pkg prefix $pkg)/lib/$pkg" -maxdepth 1 -xtype f -executable | head -1)
  [ -n "$bin" ] || { echo "no binary in $pkg"; exit 1; }
  grep -rn "reaction(\|lf_set\| -> " packages/lf-generated/$pkg/lf/*.lf > $out/$tag-lf.txt
else
  pkg=lf_generated_correspondence_fixture_${launch//_/}_federated
  gen=packages/lf-generated/$pkg/lf
  grep -rn "reaction(\|lf_schedule\|timer \| -> " $gen/*.lf $gen/*/*.lf > $out/$tag-lf.txt
fi
fail=0
for i in $(seq 1 "$runs"); do
  d=$out/$tag-r$i
  if [ "$mode" = single ]; then
    mkdir -p $d
    SYSTEM_JSON="$share/system.json" RCLLF_EXEC_CONFIG="$share/exec_config.json" \
      LD_PRELOAD=/tmp/z306_crash_backtrace.so timeout --kill-after=5 200 \
      "$bin" -o 1 sec > $d/system.log 2>&1
    rc=$?
    echo "system=$rc" | tee $d.exit
  else
    LD_PRELOAD=/tmp/z306_crash_backtrace.so \
      timeout --kill-after=5 200 scripts/fed_stop_tag_check.sh $pkg 1 $d | tee $d.exit
    rc=${PIPESTATUS[0]}
  fi
  if [ "$rc" -eq 124 ] || [ "$rc" -eq 137 ]; then
    echo "$tag r$i FAIL: run timed out (exit $rc)"
    fail=$((fail + 1))
    continue
  fi
  python3 - "$tag r$i" $d $d.exit "$case" <<'PY' || fail=$((fail + 1))
import glob, re, sys
name, d, exits, case = sys.argv[1:5]
if glob.glob(d + "/system.log"):
    # MODE=single: one process logs every node.
    pub = sub = open(d + "/system.log", errors="replace").read()
    procs = ["system"]
else:
    # The federate name is shortened with a hash (corr_legacy_<case>_<hash>).
    pubs = {"two_node": ("one_group", "two_group")}.get(case, (case,))
    pub_logs = [log for p in pubs for log in glob.glob(d + "/corr_legacy_%s_*.log" % p)]
    assert len(pub_logs) == len(pubs), pub_logs
    pub = "".join(open(log, errors="replace").read() for log in pub_logs)
    sub = open(d + "/corr_sub_2.log", errors="replace").read()
    procs = [log.rsplit("/", 1)[1][:-len(".log")] for log in pub_logs] + ["corr_sub_2"]
errs = []
def need(ok, msg):
    if not ok:
        errs.append(msg)
sent = re.findall(r"corr_pub: topic=/corr/a payload=(\S+)", pub)
got = re.findall(r"corr_sub: node=corr_sub_2 topic=/corr/a payload=(\S+)", sub)
# By hand from the timer periods over 1 s. A timer ticks first one period after
# the start. two_group: the 200 ms timer fires at 200, 400, ..., 1000 ms, each
# 500 ms lambda timer at 500 and 1000 ms. one_group: both 200 ms timers fire at
# 200, 400, ..., 1000 ms. two_node: both lists, so the subscriber merges six
# writes of two nodes at 1000 ms.
expect, at_stop = [], set()
if case in ("two_group", "two_node"):
    expect += (["A%d" % k for k in range(5)] +
               ["B%d_%d" % (t, k) for t in (1, 2, 3) for k in range(2)])
    at_stop |= {"A4", "B1_1", "B2_1", "B3_1"}
if case in ("one_group", "two_node"):
    expect += ["X%d_%d" % (t, k) for t in (1, 2) for k in range(5)]
    at_stop |= {"X1_4", "X2_4"}
need(sorted(sent) == sorted(expect), "published %s, expected %s" % (sorted(sent), sorted(expect)))
# The pass criterion covers the publishes before the stop tag (1000 ms); one at the
# stop tag may arrive or not, and the checks below leave it out.
before_stop = [p for p in sent if p not in at_stop]
need(set(got) <= set(sent), "received %s, not all published" % got)
got_all, got = got, [p for p in got if p not in at_stop]
# Every write of the stub port at one tag is counted, so the
# subscriber takes each of them.
need(sorted(got) == sorted(before_stop), "received %s, expected %s" % (got, before_stop))
# The reactions of one callback group run in a fixed order, so the group's
# publishes reach DDS in that order. Two groups at one tag run in parallel:
# their order in DDS is free, and the publisher's log order is not its write
# order, as are two publisher nodes' (two_node). Payloads start with the
# group: A/B (two_group), X (one_group).
for g in sorted({p[0] for p in before_stop}):
    mine = [p for p in got if p[0] == g]
    want = [p for p in before_stop if p[0] == g]
    need(mine == want, "group %s received %s, expected %s" % (g, mine, want))
# The handler also logs exits and the shutdown steps; a crash logs a signal or a
# thread backtrace, or an exit off the main thread.
need(not re.search(r"\*\*\* crash_backtrace: (Segmentation fault|Aborted|Bus error|thread |exit off)",
                   pub), "publisher crash trace in log")
ex = dict(l.strip().split("=", 1) for l in open(exits) if re.match(r"^\w+=\d+$", l.strip()))
for proc in procs:
    need(ex.get(proc) == "0", "%s exit %s" % (proc, ex.get(proc)))
print("%s sent=%d received=%d %s" % (name, len(sent), len(got_all), " ".join(got_all)))
for m in errs:
    print("%s FAIL: %s" % (name, m))
print("%s %s" % (name, "FAIL" if errs else "PASS"))
sys.exit(1 if errs else 0)
PY
done
echo "$tag: $((runs - fail)) of $runs runs pass"
[ "$fail" -eq 0 ]
