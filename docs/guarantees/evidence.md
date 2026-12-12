# How it is checked, what you have to trust

The [repeatability claim](index.md#the-determinism-claim) rests on checks that you can
repeat: generation and every run of a generated program check themselves, two further
checks compare the extracted model with a stock run and two runs with each other, and
the claims for `message_filters` synchronizers and tf2 lookups each have a check of
their own. All checks hold inside the
[stated limits](support-matrix.md#stated-limits) of the support matrix.

No part of rcllf is formally proven. [What you have to trust](#trusted-base) lists the
software a guarantee depends on.

## Checks built into generation and every run { #checks-that-every-run-makes }

Generation checks the program before it is built, and the program checks itself while
it runs and when it stops.

- **Every time-related value has a known source.** `colcon lf-generate` records where
  each one comes from in the [resolved model](https://github.com/CPS-RWTH/rcllf/blob/main/docs/internals/resolved-model.md) and
  refuses generation when a required value is unknown.
- **Every publish on an admitted edge is accounted for.** When the program stops, it
  prints a [reconcile summary](delivery.md#how-you-see-it). The line
  lists per edge how many publishes were expected and how each one ended.
  `"reconciled":true` means that every publish ended exactly once, as delivered or as
  reported missing.
- **A broken bound ends the run with
  [exit code 3](../guides/federation.md#exit-codes).** This covers more publishes in
  one callback than the declared bound (`burst_exceeded`), a worker thread that lagged
  more than the bound (`worker_lag_exceeded`) and a message inside one process that its
  publish did not find (`local_undelivered`).
- **A missing message is reported with its identity**, as one of the
  [outcomes](delivery.md#outcomes) and with a [log line](delivery.md#what-the-log-says).
- **A federated run checks its links.** At startup every publisher must have found its
  subscribers in the other federates, and at the end the records of the publishes
  between federates must be complete. A federate that fails one of these
  [federation checks](../guides/federation.md) exits with code 3.

## Checks that you run

### The model against a real run

The [soundness checker](../guides/inspect.md) runs your launch file under stock
ROS 2 with an LTTng trace. It compares the publishers and subscriptions that appear in
the trace with those in the model that `colcon lf-analyze` extracted. `PASS` means that
every publisher and subscription seen at run time is in the model.

### Two runs against each other

`lf-eval` reads the [LTTng traces](../guides/inspect.md) of several runs and compares
them. Its [`determinism` metric](../reference/lf-eval-metrics.md#determinism) reports
how often a callback started before the callback that triggered it had ended, and how
much the latency of each hop differs between the runs. The metric measures order and
repeatability over the recorded runs. It is an empirical check, not a formal proof.

## Synchronizers { #message-filters }

rcllf claims that a converted two-input `message_filters` synchronizer with the
ExactTime or ApproximateTime policy gives the same tuples in every run, and the tuples
that the real library gives for the same order of arrival, within the
[domain of the claim](../guides/synchronizers-and-tf2.md). The evidence is the
package `packages/src/sync_oracle_showcase`. It feeds the synchronizers corpora. A
corpus is a fixed list of input messages with their stamps, and the package
[README](https://github.com/CPS-RWTH/rcllf/tree/main/packages/src/sync_oracle_showcase)
lists every corpus with the rule of the policy that it separates.

The check has three parts.

- **The expected answer.** The program `sync_oracle` links the installed
  `message_filters` library and feeds a corpus to the policy in the LF order of
  arrival, without a ROS graph. Its output is called O1. Each corpus carries an
  `expect:` block that O1 must equal. For the ExactTime corpora the block was derived
  by hand from the headers of version 4.11.17. For the ApproximateTime corpora it
  comes from an independent Python port of `approximate_time.h`.
- **The converted run.** The same corpus runs through five synchronizer instances in
  a generated program: ExactTime with queue 1, 2 and 3, and ApproximateTime with
  queue 2 and 3. Each node logs its configuration, its tuples and its drops as
  `RCLLF_SYNC` lines.
- **The comparison.** `python3 -m lf_eval.sync_oracle` checks each instance against
  O1 in a fixed order. It prints one line per instance, either `compatible` or the
  first difference.


| Report | Meaning |
|---|---|
| `version_unpinned:<package> <found>` | A run used a library version outside the pinned one. |
| `config_mismatch:<field> ...` | Policy, queue, corpus digest or domain differ between O1 and the run, or O1 was not produced by the pinned header (`--impl ref` or a mutant). `config_mismatch:delays` means the delays of the run's input links differ from the corpus's `delays_ms`. |
| `out_of_domain: ...` | The run is outside the domain of the claim, and nothing is compared. Causes: an input has no record of an admitted edge, an input is an edge that is not admitted, two links into one input have different delays, a message was lost, or a burst exceeded its bound. Only the two inputs of the instance count, which are the admitted edges into the node on `/sync/in0` and `/sync/in1`. Each input must be the only subscription of the node on its topic. A second subscription gives `out_of_domain: second subscription on <topic>: ...`. An input that took none of the rows of its corpus is `out_of_domain` too, because nothing ties its edge to the subscription of the synchronizer. |
| `arrival_order_mismatch at dispatch <k>` | The run fed the policy in another order than the LF order of arrival. |
| `tuple_mismatch at seq <k>` | The k-th tuple or drop differs. |
| `classification_mismatch ...` | A message ended in another class than under O1. |

O1 and the converted run execute the same library code. Three further checks show that
the comparison can fail.

- A reference ExactTime policy with one changed rule differs from O1 on corpus F1, at
  the event derived by hand. Four such mutants exist: the first stamp wins, the oldest
  arrival is evicted, old entries are kept, and the queue is one longer.
- A program generated with `RCLLF_TEST_SYNC_REVERSE_DRAINS=1` takes input 1 first. It
  gives `arrival_order_mismatch at dispatch 0` on corpus B8.
- A run that drops one message on an input edge (`RCLLF_TEST_CORR_DROP_SAMPLE`) gives
  `out_of_domain: LOST on edge <id> ordinal 2 (row 2)` on corpus P1.

Corpora U1 and U2 give the two inputs different delays, set in the corpus as
`delays_ms` and in the generated program as the `after` delays of the input links. In U1
input 1 is 50 ms late, so a message of input 1 and the next message of input 0 arrive at
one logical time, and input 0 goes first. In U2 input 0 is 75 ms late and the inputs
never arrive together. Both match O1 for all five instances. Under stock ROS 2, with the
player publishing each row at its arrival time, U2 matches O1 as well.

Corpus P3 is a fork and join. One source goes through two branches into an ExactTime
join. One branch works 0 ms per row and the other 8 ms. The converted program gives the
same output of the join whichever branch has the work. Under stock ROS 2 the output of
the join changes with that choice.
`scripts/sync_stock_oracle.sh` records this contrast.

### Run the check

The container builds `sync_oracle_showcase` at its first start only when
[`ENTRYPOINT_PACKAGES`](../reference/environment-variables.md#entrypoint_packages)
names it. Without it `colcon lf` stops
with `'sync_oracle_showcase/versions.hpp' file not found` and `Analysis failed`. The
header belongs to the package itself, so the cure is the build, not the
`apt-get install` that the hint under the error suggests.

Start a shell with
`docker compose run --rm -e ENTRYPOINT_PACKAGES=sync_oracle_showcase dev bash` and
change to `/workspace/packages`. The commands build the package, record a converted run
of corpus B8, run the oracle on the same corpus and compare the two:

```bash
colcon lf --package sync_oracle_showcase
source install/setup.bash
O1=install/sync_oracle_showcase/lib/sync_oracle_showcase/sync_oracle
C=src/sync_oracle_showcase/corpora/b8.yaml
SYNC_CORPUS=$PWD/$C RCLLF_TRACE_CALLBACKS=1 timeout -s INT 12 \
  ros2 launch lf_generated_sync_oracle_showcase_corpus lf_corpus.launch.py > run.log 2>&1
$O1 --corpus $C --policy exact --queue 1 > o1_exact_q1.jsonl
python3 -m lf_eval.sync_oracle --corpus $C --log run.log --o1 exact_q1=o1_exact_q1.jsonl
```

`timeout` stops the recording after 12 seconds and exits with 124. The comparison
prints one line per instance and exits with 0 when all are compatible:

```text
exact_q1: compatible
```

Set `RCLLF_SYNC_RUNS=20` for the check of F1, B8 and P3 over 20 runs.
`scripts/sync_stock_oracle.sh <outdir>` runs the showcase under plain ROS 2 and
compares the paced P1 run with O1.

## tf2 lookups { #tf2 }

rcllf claims that a transform request through `rcllf_tf2::AcquisitionLookup`, the
[one supported form of tf2 lookup](../guides/synchronizers-and-tf2.md), ends with the
same outcome in every run.

The package `packages/src/tf2_acq_example` runs seven cases, T1 to T7: interpolation,
a stamp equal to a stored transform, a wait of one `/tf` period, a timeout, a static
frame, an unknown frame and a stamp after the last transform. Its README derives the
outcome of each case by hand.

- **The expected answer.** A plain `tf2::BufferCore` replays the same schedule of
  transforms and requests without the adapter. It gives the table that was derived by
  hand.
- **The converted run.** The generated program is checked against this table, run
  after run. The streams of outcomes are identical.
- **The records.** The adapter writes one `RCLLF_TF2 {json}` line per request
  (`tf_request`) and per outcome (`tf_outcome`), and `tf_open_at_shutdown` for a
  request that is still open at the end. Each line names the node, the adapter and
  the request id. The adapter is numbered in the order of construction on the node,
  from 0. The request id counts per adapter. `(node, adapter, id)` therefore pairs a
  request with its outcome.
- **The interval.** Request and outcome also carry the interval for which the Buffer
  holds the pair of frames at that moment, as `oldest_common` and `latest_common` in
  nanoseconds. The value is `null` when tf2 cannot connect the frames. It is
  `"unavailable"` when the path has no single exact range, which happens for a child
  frame that changed its parent and for a dynamic link stamped only at 0.
- **The comparison.** `lf_eval.tf2_acq` reads the lines and compares them with the
  table.

Under rcllf each line is also an LTTng event of the `rcllf` provider, `tf2_request` or
`tf2_outcome`. The events exist since version 1.7 of the
[trace schema](../reference/trace-schema.md) and were extended in 1.8.
`lf_eval.semantic.read_ctf` reads them.

### What the stamp scan proves

The analyzer scans where the stamp of each tf2 request comes from, accepts the
[sources that the tf2 guide lists](../guides/synchronizers-and-tf2.md) and writes the result as
[tf2 records](https://github.com/CPS-RWTH/rcllf/blob/main/docs/internals/resolved-model.md) of the resolved model. The
scan admits only the forms that it can prove from the clang AST of the node's own
translation unit, and it refuses every other form.

- Every name is the declaration that the compiler resolved, never its spelling. A
  local constant named `RCL_ROS_TIME` is not the clock enumerator of rcl.
- A message parameter keeps the provenance of its subscription only when the callback
  reads it and never writes it. This includes the message it points to.
- A callback method counts only when the node passes it to `create_subscription` as
  `std::bind(&Node::method, this, _1)` and never calls it itself.

The scan assumes that no `const_cast` removes const in order to write a stamp, and it
stays inside the node's translation unit. A write in a called function that the
translation unit does not show, and a listener inside a library the analyzer cannot
read, are outside the scan.

## What you have to trust { #trusted-base }

A guarantee of rcllf holds when each of these parts does its job. The checks on this
page find many of their faults, and none of the parts is proven correct.

| Part | Its job | What checks it |
|---|---|---|
| The analyzer (`colcon lf-analyze`) | Reads the nodes, callbacks, topics and timing values from your source code. | The [soundness checker](../guides/inspect.md) compares its model with a stock run. A callback or publish that no run exercises is not compared. |
| The generator (`colcon lf-generate`) | Writes the LF program and decides which edges are admitted. | It refuses a value without a known source. The generated program counts every publish on an admitted edge and fails the run on a difference. |
| The binding (`rcllf_binding`) | Runs your callbacks from LF reactions and delivers each sample at its tag. | The reconcile summary and the exit code 3 conditions of every run, and the comparison of two runs. |
| reactor-c, the LF C runtime | Orders the reactions by tag and advances logical time. | Its upstream tests. rcllf uses commit `2f63540d` with the seven patches in `third_party/patches/reactor-c/`, and generation refuses a runtime without them. |
| `lfc` 0.12.1, the LF compiler | Translates the LF program to C. | Its upstream tests. |
| ROS 2 Jazzy with Fast DDS (`rmw_fastrtps_cpp`) | Carries the samples. | A program with an admitted edge [refuses to start](delivery.md#when-it-applies) on another middleware or transport setting. rcllf detects a lost sample and reports it; it does not prevent the loss. |
| The clocks of the hosts | Give the physical time behind each cutoff between federates. | Nothing in rcllf. Between hosts you declare the clock bound, and rcllf does not measure it. |

Each release names the versions it was tested with in its
[changelog](https://github.com/CPS-RWTH/rcllf/blob/main/CHANGELOG.md) entry.
