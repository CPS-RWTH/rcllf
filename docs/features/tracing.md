# Record and Analyze a Trace

An LTTng trace of a running system, analyzed with `lf-eval`, gives the latency,
ordering, CPU use and drops of the run. Use it to measure what a run did, or to compare
a run of the generated program with a stock ROS 2 run.

Tracing has two steps:

- **Record.** The `tracer` Docker Compose service runs LTTng. It records the `ros2:*`
  events of every process in the run and the `rcllf:*` events of the generated
  program. The nodes need no change.
- **Analyze.** `lf-eval analyze` reads the recorded trace and the analyzer's
  `system.json`, and computes the metrics that
  [lf-eval Metrics](../reference/lf-eval-metrics.md) defines.

## Record a trace { #recording-a-trace }

The `tracer` service and the `dev` service share the host's process and IPC
namespaces, so one LTTng session sees every process. Use two terminals:

```bash
# Terminal 1: start the LTTng session
docker compose up tracer

# Terminal 2: run the system
docker compose run --rm dev ros2 launch pubsub_example bringup.launch.py

# Terminal 1, after the run: stop tracing (Ctrl-C, or from another shell)
docker compose stop tracer
```

The tracer log ends with `Trace saved to output/experiments/trace_<YYYYMMDD_HHMMSS>`.
That line names the directory of this run.

To trace the generated program instead of the stock nodes, run this in terminal 2:

```bash
docker compose run --rm dev bash -c \
  'colcon lf --package pubsub_example && ros2 lf launch pubsub_example bringup'
```

!!! warning "A plain `docker run` needs shared memory for the `rcllf` events"
    The Compose services share the host's IPC namespace. A container started with a
    plain `docker run` needs `--shm-size 1g` or `--ipc host`. Without either, the
    trace holds no `rcllf` events, and nothing reports an error.


### Where the trace lands

Each run gets its own directory under `output/experiments/`. It holds the LTTng trace
files, which `lf-eval` reads:

```text
output/experiments/trace_<YYYYMMDD_HHMMSS>/
└── ust/
```

[`EXPERIMENT_TRACE_DIR`](../reference/environment-variables.md#experiment_trace_dir)
sets another directory. A `metadata.yaml` in the run directory labels the run with a
`mode`, which the `determinism` metric uses to group runs for comparison. Without the
file, `lf-eval` reports the run as `mode=unknown`:

```yaml
mode: "lfc"        # "lfc" for the generated program, "stock" for stock ROS 2
system: "pubsub_example"
label: "pubsub_run1"
```

## Analyze a trace { #analyzing-a-trace }

`lf-eval` is on the `PATH` in the dev container; to install it on a host, see
[Code Structure](../reference/code-structure.md#install-lf-eval). Run it on a run
directory, with the `system.json` that `colcon lf` wrote for the launch file:

```bash
docker compose run --rm dev lf-eval analyze output/experiments/trace_<timestamp> \
  --system packages/lf-analysis/pubsub_example/bringup/system.json
```

`analyze` derives the chains from `system.json`, or takes one with `--chain A->B->C`. It
writes `metrics.json` and `plots/*.png` to `--out` and prints one summary table per
metric. For a 10 s run of the generated `pubsub_example`, recorded into
`/tmp/out/trace_lfc` and labeled `mode: "lfc"`, part of the output reads:

```text
System: bringup (2 nodes) [/workspace/packages/lf-analysis/pubsub_example/bringup/system.json]
Chain (derived): PublisherNode -> SubscriberNode
Reading /tmp/out/trace_lfc ...
  semantic: trace_lfc: FileNotFoundError: [Errno 2] No such file or directory: '/tmp/out/trace_lfc/semantic_events.jsonl'
  mode=lfc nodes=2 callbacks=40 span=10.0s
...
== e2e_latency ==
  run        mode  chain                          n   mean_ms  p95_ms  p99_ms  pairing           unresolved  startup  coverage  complete
  ---------  ----  -----------------------------  --  -------  ------  ------  ----------------  ----------  -------  --------  --------
  trace_lfc  lfc   PublisherNode->SubscriberNode  20  0.59     0.719   1.145   message_identity  0           0        1         True    
...
```

The derived chain is `PublisherNode -> SubscriberNode`. The table gives the latency from
the publisher's callback start to the subscriber's callback end: 20 samples, a mean of
0.59 ms. `pairing` and `complete` say how each subscriber callback was tied to the
publish it consumed, as defined under
[End-to-end latency](../reference/lf-eval-metrics.md#end-to-end-latency). The
`semantic:` line reports that `lf-eval` cannot find `semantic_events.jsonl`: it reads
the `rcllf` events from a `tracing/` folder, and the `tracer` service writes them to
`ust/`. The
[identity metrics](#metrics) of the run are then `incomplete`, and the other metrics are
computed as usual.

`lf-eval analyze` takes these options:

```text
lf-eval analyze <run-dir>... [--system system.json] [--chain A->B->C]
                             [--metrics e2e_latency,cpu,...] [--out DIR]
                             [--backend {bt2,cli}] [--max-gap-ms N]
                             [--warmup-s S] [--window-s S] [--keep-raw] [--no-plots]
                             [--fail-on-missing-edge] [--include-infra-topics]
```

| Exit code | Meaning |
|---|---|
| `0` | Success. |
| `1` | No run could be read. |
| `2` | Usage error. |
| `3` | No reader for the LTTng trace format is available. |


### Compare runs

Pass several run directories to one `analyze` call, for example a run of the generated
program and a stock run, each labeled with its `metadata.yaml`:

```bash
lf-eval analyze output/experiments/trace_<timestamp-1> \
                output/experiments/trace_<timestamp-2> \
  --system packages/lf-analysis/pubsub_example/bringup/system.json \
  --metrics e2e_latency,determinism \
  --out output/analysis/lfc_vs_stock
```

For the run above and a 10 s stock run labeled `mode: "stock"`:

```text
== e2e_latency ==
  run          mode   chain                          n   mean_ms  p95_ms  p99_ms  pairing           unresolved  startup  coverage  complete
  -----------  -----  -----------------------------  --  -------  ------  ------  ----------------  ----------  -------  --------  --------
  trace_lfc    lfc    PublisherNode->SubscriberNode  20  0.59     0.719   1.145   message_identity  0           0        1         True    
  trace_stock  stock  PublisherNode->SubscriberNode  18  0.291    0.399   0.401   message_identity  5           0        0.782609  False   

== determinism ==
  run          mode   chain    ordering    violations  rate_pct  unresolved
  -----------  -----  -------  ----------  ----------  --------  ----------
  trace_lfc    lfc    primary  PASS        0/20        0         0         
  trace_stock  stock  primary  INCOMPLETE  0/18        0         5         
```

In the stock run, 5 subscriber callbacks could not be tied to a publish
(`unresolved`), so its ordering verdict is `INCOMPLETE` and not `PASS`.


### List the metrics

```bash
lf-eval list-metrics
```

```text
Available metrics:

  cpu              CPU utilisation/overhead (/proc sampling beside the trace estimate)
  determinism      Ordering invariant, timer jitter, and cross-run reproducibility (cross-run)
  drops            Message drops and queue overflows (publish-vs-delivered, failed takes)
  e2e_latency      Per-chain end-to-end latency distributions and per-hop latency
  output_count     Published values per output topic (outputs.jsonl), group mean
  reproducibility  cross-run per-node callback sequence identity, per mode (cross-run)
  topology         Static vs runtime pub/sub topology diff (soundness checker)

Add your own: subclass lf_eval.metrics.registry.Metric, decorate with @register("name"),
and import it from lf_eval/metrics/__init__.py.
```

### Measure CPU from `/proc` { #measure-cpu-from-proc }

The CPU figure from the trace is the time spent in callbacks, not CPU time.
`lf-eval sample-cpu` measures CPU time from `/proc` while the system runs. Start it in a
third terminal, next to the tracer and the run:

```bash
lf-eval sample-cpu --patterns pubsub_publisher,pubsub_subscriber \
  --out output/experiments/trace_<timestamp>/cpu_proc.json \
  --warmup 5 --window 30
```

It reads the CPU times of each process whose command line matches a pattern, skips the
warmup, samples over the window and writes `cpu_proc.json` into the run directory. The
`cpu` metric then reports both figures side by side.

## Metrics { #metrics }

Each metric has its definition, its inputs and its plot in
[lf-eval Metrics](../reference/lf-eval-metrics.md):

| Metric | Definition |
|---|---|
| <a id="end-to-end-latency"></a>End-to-end latency | [`e2e_latency`](../reference/lf-eval-metrics.md#end-to-end-latency) |
| <a id="determinism"></a>Determinism | [`determinism`](../reference/lf-eval-metrics.md#determinism) |
| <a id="cpu-utilisation"></a>CPU utilisation | [`cpu`](../reference/lf-eval-metrics.md#cpu-utilisation) |
| <a id="drops"></a>Drops | [`drops`](../reference/lf-eval-metrics.md#drops) |
| <a id="extending-adding-a-metric-via-the-registry"></a>Adding a metric | [Adding a metric](../reference/lf-eval-metrics.md#extending-adding-a-metric-via-the-registry) |

The [`rcllf` events](../reference/trace-schema.md) of the generated program name each
message, so `lf-eval` follows a message from its publish to the reaction that consumed
it by identity, with no timestamp comparison. It reports these results as
[identity metrics](../reference/lf-eval-metrics.md#identity-metrics), each with three
[status codes](../reference/trace-schema.md#status-codes). `lf-eval` reads these events
from a `tracing/` folder in the run directory; a run recorded with the `tracer` service
has `ust/` instead, which leaves its identity metrics `incomplete`.

## Next steps

- [lf-eval Metrics](../reference/lf-eval-metrics.md): what each number in the summary
  means.
- [Check the Model Against a Real Run](soundness.md): compare the topics seen in a
  trace with the analyzer's model.
