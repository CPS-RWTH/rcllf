# lf-eval Metrics

`lf-eval analyze` computes the metrics below from a trace recorded as in
[Record and Analyze a Trace](../features/tracing.md).

## Terms

- A **chain** is a path of nodes through the system, from a source node to a sink
  node, along topic connections. `lf-eval` derives the chains from `system.json`, or
  takes one from `--chain A->B->C`.
- A **hop** is one link of a chain, from one node to the next.
- An **activation** is one run of a callback of the downstream node of a hop.
- **Pairing** decides which upstream callback run produced the message that an
  activation used. `lf-eval` pairs by message identity where the trace names the
  message, and by timestamps otherwise.
- A **gated hop** leaves a node that owns a timer and subscriptions and publishes only
  from its timer. Such a node re-times its input data on its own schedule.
- A **claim** is a statement the report makes about a run, for example that every
  message on an edge reached its subscriber. The report lists the claims in its
  "Claims" table with a status.

Each run directory has a `mode`, read from its `metadata.yaml`: `lfc` for a run of the
generated program, `stock` for a stock ROS 2 run.

## The metrics

| Metric | Reads | Section |
|---|---|---|
| `e2e_latency` | callback events of the trace, `system.json` | [End-to-end latency](#end-to-end-latency) |
| `determinism` | the same, across several runs | [Determinism](#determinism) |
| `cpu` | callback events, `cpu_proc.json` | [CPU utilisation](#cpu-utilisation) |
| `drops` | publish and take events | [Drops](#drops) |
| `output_count` | `outputs.jsonl` | counts the published values per output topic |
| `reproducibility` | callback events, across several runs | compares each node's callback sequence across runs of one mode |
| `topology` | `system.json` and the trace | diffs the static pub/sub graph against the one seen at run time, see [Check the Model Against a Real Run](../features/soundness.md) |

Every metric gets one or more runs and returns a summary table and plot data. A metric
whose inputs are missing returns a result with `available=False` and a note, and
`analyze` reports it as "skipped".

## End-to-end latency { #end-to-end-latency }

**What it measures.** The latency of each chain, from the first node's
`callback_start` to the last node's `callback_end`, and the latency of each hop.

**What it needs.** `callback_start` and `callback_end` events, and a `system.json` to
derive the chains.

### Pairing by message identity

A stock run is paired by message identity when its trace has `rmw_publish`, `rmw_take`
and the `vpid` and `vtid` contexts that `docker/trace.sh` adds. Three rules tie a
message to callbacks:

- `rmw_publish.timestamp` equals `rmw_take.source_timestamp` for the same message.
- A take belongs to the next callback of that subscription on its thread.
- A publish belongs to the callback running on its thread.

Each activation is paired with the upstream callback run that published the message
it consumed. The chain latency follows the same messages through every hop. An
activation is `unresolved` when its take cannot be attributed (two takes before one
callback, a take for another subscription) or when its message was published twice.

A run of the generated program is paired from the ROS trace in the same way, unless its
run directory holds three more inputs: the `rcllf_trace_manifest.json` that the
analyzer writes next to `system.json` (in `packages/lf-analysis/<package>/<launch>/`),
the run's `system.json`, and the `rcllf` events in a `tracing/` folder. Then `lf-eval`
pairs the run from the `rcllf` dispatch events: a `CORR_SUB` dispatch names the message
it consumes by writer GID and ordinal, and a `publication` event names the dispatch
that produced it. The hop records name the source in `identity_source`:
`lfc_dispatch` for the dispatch events, `ros_trace` for the ROS trace. When the
manifest is present but the dispatch events cannot be read, the run has no identity
evidence and the result note says why.

The pairing method is chosen once per run. A run with identity evidence pairs every hop
of every chain by identity, and a hop whose message was never traced is `unresolved`.

### Analysis window

With `--warmup-s` and `--window-s`, pairs are formed on the whole trace, and only the
judged activations must start inside the window. A message published just before the
window and consumed inside it is paired.

### Outcomes

Every activation of an identity-paired hop has exactly one outcome. The hop record
lists each count, also when it is 0:

| Outcome | Meaning |
|---|---|
| `paired` | The trace names the upstream callback run whose message was used. |
| `unresolved` | The data may be the upstream's, but the trace does not name it: no attributed take, a message published twice, an untraced message, or two candidate inputs that overlap in time. |
| `startup` | A timer tick before the node took any input. |
| `other_input` | The activation used another node's message. |
| `not_chain_data` | The activation is a callback of a subscription that `system.json` does not declare for its node (`communication.topics`), such as `/parameter_events`. |

Every input that `system.json` declares is chain data. An activation of a declared
input whose publications the trace lost is `unresolved`.

`coverage` is `paired / (paired + unresolved)`. `complete` is true when no activation
is unresolved and at least one is paired. A chain is `complete` when the chain and
every hop are complete. `lf-eval` prints `unresolved` and `startup` next to each chain
and hop. The hop pairing and the chain walk use one rule,
`lf_eval.chain_latency.upstream_of`.

### Timestamp fallback

A run with no identity evidence pairs every hop by timestamps: an upstream
`callback_end` with the first downstream `callback_start` after it. Intra-process
delivery has no `rmw_publish`, and older traces lack the thread contexts, so both fall
back. Such a result has `complete: null` (unknown), and the ordering verdict of
[Determinism](#determinism) is `INCOMPLETE`. The fallback has no default window.
`--max-gap-ms N` drops pairs further apart than N ms, and the result counts them as
`excluded_by_window`. Each hop names the method that ran in its `pairing` field
(`message_identity` or `timestamp`), and the chain in `e2e_pairing`.

!!! warning "Timestamp pairing can err in both directions"
    A hop can pair with a callback run that a different message triggered. An
    unrelated downstream callback that starts first makes the latency too small, and
    a lost or late message can make it too large. A timestamp-paired hop is a profile,
    not a bound. Its result carries `evidence: heuristic_timestamp_pairing`, and the
    report shows it under "Physical profiles (heuristic pairing)". Such a result cannot
    back a correspondence, chain or reproducibility claim: `lf-eval` raises
    `EvidenceRejected`. Where the `rcllf` provider traced the edge, the
    [identity metrics](#identity-metrics) measure it instead.

### Gated hops

`lf-eval` finds gated nodes in `system.json` and pairs the hops that leave them from the
node's timer runs, not from its subscription callbacks. Under message identity a timer
run is paired with the producer of the newest message the node took before it. The
activation is `unresolved` when that newest input has no traced producer, when an
earlier input was still running at the tick, or when two candidate inputs overlap in
time. A tick before any input is `startup`.

**What the plot shows.** A CDF and a histogram of the chain latency, clipped at the
99.5th percentile. The title states the clipping, for example "Distribution (≤p99.5; 6
outlier(s) clipped)". The plot uses all samples. `--keep-raw` also writes them into
`metrics.json`, which is off by default because the samples can be large.

## Determinism { #determinism }

**What it measures.** Ordering and reproducibility. Both numbers are measurements of
the recorded runs, evidence for determinism rather than a proof of it.

1. The **ordering invariant**: for each hop that is not gated, the paired downstream
   `callback_start` must not come before the upstream `callback_end`. It is reported
   as a violation rate.
2. **Cross-run reproducibility**: for the same chain and hop, a pairwise
   Kolmogorov-Smirnov (KS) test and the coefficient of variation across several runs
   of one mode.

Every run with at least one paired sample on a hop takes part in the KS test. Each
comparison lists both sample sizes (`n_a`, `n_b`) next to its p-value. A run without a
sample on the hop is listed in `excluded_runs`. A hop with fewer than two sampled runs
has no comparison and is listed under `hops_without_comparison`.

The ordering verdict is one of:

| Verdict | When |
|---|---|
| `FAIL` | Any violation. |
| `INCOMPLETE` | The evidence does not cover the chain: an identity-paired hop with an unresolved activation, a hop that is not gated and has no pair, or a timestamp-paired run. |
| `PASS` | Neither of the two above. |
| `N/A` | No hop could be paired and no activation was left unresolved. |

**What it needs.** The inputs of end-to-end latency. The cross-run comparison needs
several run directories in one `analyze` call. Timer jitter also needs each timer's
period, from `system.json` or else from the trace's `rcl_timer_init.period`. The KS
test uses `scipy` when it is installed; without it, `lf-eval` computes the statistic
itself and reports the p-value as `NaN`.

**What the plot shows.** The violation rate per hop as a bar chart and, with several
runs of one mode, the hop latency distribution of each run on one plot.

## CPU utilisation { #cpu-utilisation }

**What it measures.** The CPU cores the traced system used, as two estimates side by
side, and their relative gap `trace_vs_proc`: the trace estimate minus the `/proc`
estimate, divided by the `/proc` estimate. The two estimates measure different
quantities, so the metric gives no verdict on the gap.

**What it needs.** The trace estimate needs `callback_start` and `callback_end` pairs;
it is the time spent in callbacks divided by the trace span. The `/proc` estimate needs
a `cpu_proc.json` in the run directory, written by
[`lf-eval sample-cpu`](../features/tracing.md#measure-cpu-from-proc) during the same
run.

!!! warning "The trace estimate is callback wall-clock time"
    The time spent in callbacks leaves out executor spin time, DDS and RMW threads and
    any work outside a traced callback. It includes the time a callback spent
    preempted or blocked. It is therefore neither a lower nor an upper bound on CPU
    use. Use the `/proc` estimate when it is available.

**What the plot shows.** The cores used, from the trace and from `/proc`, against the
machine's core count: the count in `cpu_proc.json` (set with `lf-eval sample-cpu
--cores N`), or else `os.cpu_count()`.

## Drops { #drops }

**What it measures.** Message loss and queue overflow. ROS 2 has no tracepoint for a
dropped message, so the metric estimates drops from three counts:

1. **Failed takes**: `rmw_take` events with `taken == 0`. The executor woke up and
   found no message.
2. **Publish-vs-delivered shortfall**: the publishes per topic (`rcl_publish`, named
   through `rcl_publisher_init.topic_name`) times the expected number of subscribers,
   against the downstream callbacks seen on that topic. A shortfall counts as drops. A
   surplus is reported but not counted: it comes from messages in flight before the
   trace started, or from intra-process delivery that bypasses `rcl_publish`.
3. **Startup and shutdown skew**: messages in flight when the trace starts or stops make
   the counts approximate. The raw counts are reported next to the differences, and no
   warmup is trimmed.

**What it needs.** `rmw_take`, `rcl_publish`, `rcl_publisher_init` and the
subscription callback events, and optionally `system.json` for the QoS depth. The
infrastructure topics `/rosout`, `/parameter_events`, `/events/*` and `/clock` are left
out unless `--include-infra-topics` is given.

**What the plot shows.** Published and delivered counts per topic and the failed-take
rate.

## Identity metrics { #identity-metrics }

The `rcllf` provider of the generated program records the identity of every message it
tracks, so these metrics never pair by timestamps. They land in the `semantic` block of
`metrics.json` (`rcllf.semantic_report/1`) and in the report's "Claims" table. Each
claim carries three statuses, listed in the
[Semantic Trace Schema](trace-schema.md#status-codes).

| Metric | Content |
|---|---|
| `semantic_correspondence` | The outcome table per edge. |
| `semantic_chain` | For each source dispatch, the walk by message identity to every sink, with the logical time between them. |
| `semantic_hop_latency` | The time from a publication event to the dispatch of the same message, on one host. |
| `semantic_arrival_lag` | For each message, its arrival on the receiver's LF clock minus the tag of its dispatch. It shows whether an `after` delay held, without pairing clocks across hosts. |

## Adding a metric { #extending-adding-a-metric-via-the-registry }

A metric registers itself with `lf_eval.metrics.registry`. `--metrics` and
`list-metrics` then pick it up with no change to the command line code.

```python
from lf_eval.metrics.registry import Metric, MetricResult, register


@register("retries")
class RetryMetric(Metric):
    summary = "Message retry counts per topic"

    def compute(self, runs, system=None, chains=(), **options):
        # runs: all Run objects passed to `analyze` in this invocation
        # return MetricResult(available=False, note="...") if inputs are missing
        return MetricResult(name=self.name, data={...}, summary_rows=[...])

    def plot(self, result, outdir):
        return []  # list of written Paths
```

Import the module from `lf_eval/metrics/__init__.py`, so that the `@register`
decorator runs at import time.

- `compute` receives all runs of the call at once, so a cross-run metric such as the KS
  test of `determinism` needs nothing extra.
- When an input is missing, return `MetricResult(available=False, note=...)`. `analyze`
  then reports the metric as "skipped" and goes on.
- Attach the raw samples to the `MetricResult` as an extra attribute (see
  `raw_samples_by_mode` in `e2e_latency.py`). The plots then use all samples while
  `metrics.json` stays small.

## Limits

- Nodes are attributed through the trace's handle chain (`rcl_node_init` gives the node
  name) or a symbol name pattern, never through the `procname`, `vpid` and `vtid`
  contexts.

## Next steps

- [Record and Analyze a Trace](../features/tracing.md): record a run and compute these
  metrics.
- [Semantic Trace Schema](trace-schema.md): the `rcllf` events the identity metrics
  read.
