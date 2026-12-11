#!/bin/bash
# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
#
# A stop tag publish from another reactor than the edge close.
# Builds per-node federated correspondence_fixture corr_stop_two_group and runs
# it <runs> times with -o 1 sec. Group a (one 200 ms timer on
# /corr/a) hosts the edge close, group b (four 500 ms timers on the untracked
# /corr/q) publishes at the stop tag from LF level 4, after the close at level 3. A run passes when
# both federates exit 0, the publisher logs 5 publishes on /corr/a and 8 on
# /corr/q, exactly one reconcile summary and one untracked_by_topic line exist,
# and the reconcile counts the same 5 and 8 with publications equal accepted.
# Exits nonzero when any run fails. Logs land in output/experiments/z23-285/<tag>-r<i>/.
#
# Usage (inside the dev container, from /workspace):
#   scripts/fed_cross_reactor_stop_check.sh <tag> [runs]
tag="$1"; runs="${2:-1}"
cd /workspace
out=output/experiments/z23-285
mkdir -p $out
source /opt/ros/jazzy/setup.bash
export MAKEFLAGS=${MAKEFLAGS:--j3}
(cd packages && colcon build --symlink-install --packages-up-to rcllf_binding \
  correspondence_fixture --parallel-workers 2 > /tmp/z23_build.log 2>&1) \
  || { tail -30 /tmp/z23_build.log; exit 1; }
source packages/install/setup.bash
LF_LAUNCH=corr_stop_two_group FEDERATE=per-node docker/lf_build.sh correspondence_fixture \
  > $out/$tag-build.log 2>&1 || { tail -30 $out/$tag-build.log; exit 1; }
pkg=lf_generated_correspondence_fixture_corrstoptwogroup_federated
gen=packages/lf-generated/$pkg/lf
grep -rn "reaction(\|corr_close\|timer " $gen/corr_stop_two_group_publisher/*.lf \
  > $out/$tag-publisher-lf.txt
fail=0
for i in $(seq 1 "$runs"); do
  d=$out/$tag-r$i
  timeout --kill-after=5 200 scripts/fed_stop_tag_check.sh $pkg 1 $d | tee $d.exit
  # 124/137: timeout cut the run short. Other codes come from the helper's final
  # wait on the RTI it TERMs, federate exits are checked from $d.exit below.
  rc=${PIPESTATUS[0]}
  if [ "$rc" -eq 124 ] || [ "$rc" -eq 137 ]; then
    echo "$tag r$i FAIL: run timed out (exit $rc)"
    fail=$((fail + 1))
    continue
  fi
  python3 - "$tag r$i" $d $d.exit <<'PY' || fail=$((fail + 1))
import json, re, sys
name, d, exits = sys.argv[1], sys.argv[2], sys.argv[3]
log = open(d + "/corr_stop_two_group_publisher.log", errors="replace").read()
errs = []
def need(ok, msg):
    if not ok:
        errs.append(msg)
seen = {t: len(re.findall(r"corr_pub: topic=" + t + " ", log)) for t in ("/corr/a", "/corr/q")}
# By hand from the timer periods: a timer ticks first one period after the start, and
# the stop tag (1 s) is the last tag. 200 ms gives 5, four 500 ms timers 8.
need(seen == {"/corr/a": 5, "/corr/q": 8}, "observed %s, expected 5 on /corr/a, 8 on /corr/q" % seen)
sums = re.findall(r'rcllf corr: (\{"event":"reconcile".*\})$', log, re.M)
tops = re.findall(r"rcllf corr: untracked_by_topic (\{.*\})$", log, re.M)
need(len(sums) == 1, "%d reconcile summaries, expected 1" % len(sums))
need(len(tops) == 1, "%d untracked_by_topic lines, expected 1" % len(tops))
ex = dict(l.strip().split("=", 1) for l in open(exits) if re.match(r"^\w+=\d+$", l.strip()))
need(ex.get("corr_stop_two_group_publisher") == "0", "publisher exit %s" % ex.get("corr_stop_two_group_publisher"))
need(ex.get("corr_sub_2") == "0", "subscriber exit %s" % ex.get("corr_sub_2"))
if len(sums) == 1 and len(tops) == 1:
    s, t = json.loads(sums[0]), json.loads(tops[0])
    e = s["edges"][0]
    need(s["publications"] == s["accepted"] and s["failed"] == 0,
         "publications %d != accepted %d (failed %d)" % (s["publications"], s["accepted"], s["failed"]))
    need(s["admitted_origin"] == seen["/corr/a"],
         "/corr/a published %d, reconcile admitted_origin %d" % (seen["/corr/a"], s["admitted_origin"]))
    need(t.get("/corr/q", 0) == seen["/corr/q"],
         "/corr/q published %d, reconcile counted %d" % (seen["/corr/q"], t.get("/corr/q", 0)))
    need(sum(t.values()) == s["untracked"],
         "untracked_by_topic sums to %d, summary untracked %d" % (sum(t.values()), s["untracked"]))
    need(s["publications"] == s["admitted_origin"] + s["refused_origin"] + s["untracked"],
         "publications %d != admitted + refused + untracked" % s["publications"])
    # The d = 0 link's message of the stop tag lands on the stop tag, so it counts as
    # sent, not at stop.
    need((e["egress_records"], e["egress_sent"], e["egress_unsent"], e["egress_at_stop"]) == (5, 5, 0, 0),
         "egress records/sent/unsent/at_stop %s, expected 5/5/0/0" % [e[k] for k in
         ("egress_records", "egress_sent", "egress_unsent", "egress_at_stop")])
    print("%s a=%d q=%d publications=%d accepted=%d untracked=%d untracked_by_topic=%s" % (
        name, seen["/corr/a"], seen["/corr/q"], s["publications"], s["accepted"], s["untracked"],
        json.dumps(t, separators=(",", ":"))))
for m in errs:
    print("%s FAIL: %s" % (name, m))
print("%s %s" % (name, "FAIL" if errs else "PASS"))
sys.exit(1 if errs else 0)
PY
done
echo "$tag: $((runs - fail)) of $runs runs pass"
[ "$fail" -eq 0 ]
