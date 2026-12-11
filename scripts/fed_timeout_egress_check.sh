#!/bin/bash
# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
#
# An LF timeout puts the stop tag at (start + T, 0), where the
# publisher's timer also fires. Builds per-node federated pubsub_example and
# runs it <runs> times with -o 3 sec. Per run it prints the publisher's
# `Publishing:` count, the subscriber's `I heard` count and the egress
# reconcile counts. Logs land in output/experiments/z17-280/<tag>-r<i>/.
#
# Usage (inside the dev container, from /workspace):
#   scripts/fed_timeout_egress_check.sh <tag> [runs]
tag="$1"; runs="${2:-1}"
cd /workspace
mkdir -p output/experiments/z17-280
source /opt/ros/jazzy/setup.bash
export MAKEFLAGS=-j8
(cd packages && colcon build --symlink-install --packages-up-to rcllf_binding pubsub_example \
  --parallel-workers 4 > /tmp/z17_base_build.log 2>&1) || { tail -30 /tmp/z17_base_build.log; exit 1; }
source packages/install/setup.bash
FEDERATE=per-node docker/lf_build.sh pubsub_example > output/experiments/z17-280/$tag-build.log 2>&1 \
  || { tail -30 output/experiments/z17-280/$tag-build.log; exit 1; }
gen=packages/lf-generated/lf_generated_pubsub_example_bringup_federated/lf
grep -rn "reaction(\|corr_close" $gen/publisher_node/*.lf > output/experiments/z17-280/$tag-publisher-lf.txt
for i in $(seq 1 "$runs"); do
  d=output/experiments/z17-280/$tag-r$i
  timeout --kill-after=5 200 scripts/fed_stop_tag_check.sh \
    lf_generated_pubsub_example_bringup_federated 3 $d
  pub=$(ls $d/*publisher*.log); sub=$(ls $d/*subscriber*.log)
  echo "$tag r$i publishing=$(grep -c 'Publishing:' $pub) heard=$(grep -c 'I heard' $sub)" \
    "summary=$(grep -o '"egress_records":[0-9]*,"egress_sent":[0-9]*,"egress_unsent":[0-9]*,"egress_at_stop":[0-9]*' $pub)"
done
