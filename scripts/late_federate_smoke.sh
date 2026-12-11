#!/bin/bash
# Copyright 2026 rcllf Contributors
# SPDX-License-Identifier: Apache-2.0
#
# Smoke check: start the RTI and the publisher federate of the federated
# pubsub_example, then the subscriber federate DELAY seconds later (more than
# the RTI's 10 s accept timeout). ORDER=sub-first swaps the two (the
# subscriber's peer-to-peer accept loop then waits for the publisher).
# Logs go to OUTDIR. Run inside the dev image after building the federation:
#   FEDERATE=/workspace/packages/src/pubsub_example/federation.yaml \
#     docker/lf_build.sh pubsub_example
#   [ORDER=sub-first] scripts/late_federate_smoke.sh <RTI binary> <outdir> [delay_s] [run_s]
set -u
RTI_BIN=${1:?RTI binary}
OUT=${2:?outdir}
DELAY=${3:-12}
RUN=${4:-12}
PKG=lf_generated_pubsub_example_bringup_federated
mkdir -p "$OUT"
set +u  # the ROS setup scripts read unset variables
source /opt/ros/jazzy/setup.bash
source /workspace/packages/install/setup.bash
set -u
export RTI_PORT=${RTI_PORT:-$((20000 + RANDOM % 20000))}
export ROS_DOMAIN_ID=${SMOKE_DOMAIN_ID:-$((100 + RANDOM % 100))}  # never the shared default
ORDER=${ORDER:-pub-first}
first=publisher; second=subscriber
[ "$ORDER" = sub-first ] && { first=subscriber; second=publisher; }
echo "rti=$RTI_BIN port=$RTI_PORT domain=$ROS_DOMAIN_ID delay=${DELAY}s order=$ORDER" | tee "$OUT/meta.txt"

setsid stdbuf -o0 -e0 "$RTI_BIN" -n 2 -p "$RTI_PORT" > "$OUT/rti.log" 2>&1 &
rti=$!
sleep 1
launch() {
  setsid ros2 launch "${PKG}_$1_node" "lf_$1nodesystem.launch.py" > "$OUT/$1.log" 2>&1 &
}
launch $first
pub=$!
sleep "$DELAY"
alive_before=no; kill -0 "$rti" 2>/dev/null && alive_before=yes
echo "rti_alive_when_${second}_starts=$alive_before" | tee -a "$OUT/meta.txt"
launch $second
sub=$!
sleep "$RUN"
for p in $pub $sub; do kill -INT -- "-$p" 2>/dev/null; done
sleep 5
for p in $pub $sub $rti; do kill -KILL -- "-$p" 2>/dev/null; done
wait "$rti"; echo "rti_exit=$?" | tee -a "$OUT/meta.txt"
wait 2>/dev/null
