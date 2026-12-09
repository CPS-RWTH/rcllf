# Inspect a System

rcllf shows a converted system at four levels: the log of a run, the graphs of what the
analyzer read, an LTTng trace of what a run did, and a check of the analyzer's model
against a real run.

## Read the log and the generated program

The log of a run names everything rcllf took over. Every callback that rcllf calls has
a `Bound timer` or `Bound subscription` line, and every topic with publication
correspondence has an `rcllf corr: admitted edge` line.
[Quickstart step 3](../start/quickstart.md#3-run-it-under-rcllf) explains both kinds of
line.

The generated LF program is in `lf-analysis/<package>/<launch>/lf/*.lf`.
[Your first run](../tutorials/first-run.md#4-generate) explains one such file part by
part.

## Draw the graphs

`colcon lf-analyze` draws the system it read as Graphviz graphs. All graphs are drawn
from the analyzer's `system.json`, the model that the generator converts. Check them
for the nodes, topics and callbacks you expect before you generate code.

`colcon lf` analyzes with `--format json`, which writes the model and
`launch/launch_graph.svg` only. The graphs come from `colcon lf-analyze` run on its
own:

```bash
docker compose run --rm dev colcon lf-analyze --package pubsub_example
```

One run analyzes every launch file of the package (four for `pubsub_example`) and
writes each result to `packages/lf-analysis/<package>/<launch-stem>/`. The graphs are
in the `viz/` folder there. Open the SVG files in a browser. For
`pubsub_example/bringup`, the default writes:

```text
viz/comm_graph.pdf
viz/comm_graph.svg
viz/launch_graph.pdf
viz/launch_graph.svg
viz/nodes/publisher_node_internals.pdf
viz/nodes/publisher_node_internals.svg
viz/nodes/subscriber_node_internals.pdf
viz/nodes/subscriber_node_internals.svg
viz/system_graph.pdf
viz/system_graph.svg
viz/topology.svg
```

`--format` selects what is written:

| Option | Writes |
|---|---|
| `--format all` (the default) | the JSON model, SVG graphs and a PDF of each graph except `viz/topology.svg` |
| `--format svg` | the JSON model and SVG graphs |
| `--format pdf` | the JSON model and PDF graphs (`viz/topology.svg` and `launch/launch_graph.svg` stay SVG) |
| `--format json` | the JSON model only, no `viz/` folder |

`--viz-only` redraws the graphs from an existing `system.json` without analyzing
again. The `dot` program of the `graphviz` package draws the graphs; the dev container
has it.

`scripts/reviz.py path/to/system.json` redraws the graphs on a host without Docker or
ROS 2. It needs Python and `dot` on the host (`sudo apt install graphviz` on
Ubuntu/Debian, `brew install graphviz` on macOS).

Remappings, launch arguments and composable-container membership are in `system.json`
([system.json](https://github.com/CPS-RWTH/rcllf/blob/main/docs/internals/system-json.md))
but are not drawn.

### Launch graph

`viz/launch_graph.svg`, also written to `launch/launch_graph.svg`: what the launch file
starts and its include hierarchy.

- **Blue boxes:** launch files (package and file name)
- **Yellow ellipses:** ROS 2 nodes (package and node name)
- **Dashed boxes:** group actions with a namespace
- **Edges:** include relationships

### Node internals

`viz/nodes/<node_name>_internals.svg`: one node's internal structure, what triggers
what.

- **Diamonds:** triggers (timers, subscriptions, service servers, action servers),
  with their callback groups. Service servers are pink.
- **Green boxes:** callbacks with their parameters
- **Salmon boxes:** publishers
- **Pink boxes:** service clients
- **Purple boxes:** action clients
- **Gray text:** member variables, with edges for reads and writes
- **Yellow note:** declared parameters with types and defaults
- **Edges:** trigger to callback, callback to publisher, callback to variable

### Communication graph

`viz/comm_graph.svg`: the communication between nodes.

- **Blue boxes:** nodes
- **Solid black edges:** topic connections, labeled with topic name and message type
- **Dashed blue edges:** service connections (client to server)
- **Bold purple edges:** action connections (client to server)

### System graph

`viz/system_graph.svg`: all layers of the system in one view.

- **Blue cluster borders:** launch file scopes
- **Dashed gray clusters:** namespace groups
- **Yellow record boxes:** nodes with a summary (timer count, topics, services)
- **Edges between nodes:** the same as in the communication graph

### LF-style diagram { #topology }

`viz/topology.svg`: the system drawn in the style of an LF program, with one box per
node with its ports and reactions, and wires for the topics between them. It is always
written as SVG. Its layout suits linear pipelines. On systems with many fan-in and
fan-out edges the wires can overlap; use the system graph there.

## Record a trace { #recording-a-trace }

An LTTng trace of a running system, analyzed with `lf-eval`, gives the latency,
ordering, CPU use and drops of the run. Use it to measure what a run did, or to compare
a run of the generated program with a stock ROS 2 run.

The `tracer` Docker Compose service runs LTTng. It records the `ros2:*` events of every
process in the run and the `rcllf:*` events of the generated program. The nodes need no
change. The `tracer` service and the `dev` service share the host's process and IPC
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


### Where the trace lands { #where-the-trace-lands }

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

`lf-eval analyze` reads a recorded trace and the analyzer's `system.json`, and computes
the metrics that [lf-eval Metrics](../reference/lf-eval-metrics.md) defines. `lf-eval`
is on the `PATH` in the dev container; to install it on a host, see
[Code Structure](https://github.com/CPS-RWTH/rcllf/blob/main/docs/internals/code-structure.md).
Run it on a run directory, with the `system.json` that `colcon lf` wrote for the launch
file:

```bash
docker compose run --rm dev lf-eval analyze output/experiments/trace_<timestamp> \
  --system packages/lf-analysis/pubsub_example/bringup/system.json
```

`analyze` derives the chains from `system.json`, or takes one with `--chain A->B->C`. It
writes `metrics.json` and `plots/*.png` to `--out` and prints one summary table per
metric. For an 11 s run of the generated `pubsub_example`, recorded into
`/tmp/out/trace_lfc` and labeled `mode: "lfc"`, part of the output reads:

```text
System: bringup (2 nodes) [/workspace/packages/lf-analysis/pubsub_example/bringup/system.json]
Chain (derived): PublisherNode -> SubscriberNode
Reading /tmp/out/trace_lfc ...
  mode=lfc nodes=2 callbacks=44 span=11.1s
...
== e2e_latency ==
  run        mode  chain                          n   mean_ms  p95_ms  p99_ms  pairing           unresolved  startup  coverage  complete
  ---------  ----  -----------------------------  --  -------  ------  ------  ----------------  ----------  -------  --------  --------
  trace_lfc  lfc   PublisherNode->SubscriberNode  22  0.619    0.673   1.358   message_identity  0           0        1         True    
...
```

The derived chain is `PublisherNode -> SubscriberNode`. The table gives the latency from
the publisher's callback start to the subscriber's callback end: 22 samples, a mean of
0.62 ms. `pairing` and `complete` say how each subscriber callback was tied to the
publish it consumed, as defined under
[End-to-end latency](../reference/lf-eval-metrics.md#end-to-end-latency). The `tracer`
service writes no run manifest, so the [identity metrics](#metrics) of the run are
`incomplete(no_run_manifest)`.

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
| `1` | No run could be read, or `--fail-on-missing-edge` is set and the [model check](#soundness) found a `missing_from_model` edge. |
| `2` | Usage error. |
| `3` | No reader for the LTTng trace format is available. |

`lf-eval list-metrics` prints the names of the metrics that `--metrics` takes.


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

### Metrics { #metrics }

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
[status codes](../reference/trace-schema.md#status-codes).

## Check the model against a real run { #soundness }

The analyzer reads your sources and can miss a real connection without reporting it:
a topic name built by string concatenation, a helper method it does not follow, or a
call wrapped in a macro. The soundness checker finds such gaps. It runs your original
launch file, records an LTTng trace of the run, and compares the publishers and
subscriptions created at run time with the ones in the analyzer's `system.json`. The
model is *sound* when it holds every connection that the running system makes.

```bash
docker compose --profile lf run --rm soundness-check
```

This checks `pubsub_example` with its `bringup` launch file for 20 seconds. A run with
`-e SOUNDNESS_DURATION=10` prints, without the launch log:

```text
==> [1/4] colcon lf-analyze --package pubsub_example
...
==> [2/4] LTTng session ros2_trace_soundness_pubsub_example_bringup_20261127_100705 -> /workspace/output/experiments/soundness/pubsub_example-bringup/<run>/tracing
==> [3/4] bounded run: timeout --foreground 10s ros2 launch pubsub_example bringup.launch.py
...
==> [4/4] lf-eval analyze --metrics topology
System: bringup (2 nodes) [/workspace/packages/lf-analysis/pubsub_example/bringup/system.json]
...
== topology ==
  run                                               mode     missing_from_model  unobserved_in_runtime  unmatched_nodes
  ------------------------------------------------  -------  ------------------  ---------------------  ---------------
  soundness_pubsub_example_bringup_20261127_100705  unknown  0                   0                      0

Written: /workspace/output/experiments/soundness/pubsub_example-bringup/<run>/analysis/metrics.json

===================================================================
PASS: pubsub_example/bringup ... no runtime edges missing from the static model
  unobserved_in_runtime:  0  (declared edge never traced; informational)
  unmatched_nodes:        0
===================================================================
```

The four steps are: analyze the package, open an LTTng session, run your original
launch file (the stock nodes, not the generated program) for the set time, and compare
the trace with `system.json`. `PASS` means that every publisher and subscription seen
at run time is in the model. The container exits with 0.

Compose reads these environment variables (set them with `-e NAME=value`):

| Variable | Default | Meaning |
|---|---|---|
| `SOUNDNESS_PACKAGE` | `pubsub_example` | The package to check. |
| `SOUNDNESS_LAUNCH` | `bringup` | The launch file stem. |
| `SOUNDNESS_DURATION` | `20` | Seconds the launch file runs. |
| `SOUNDNESS_STRICT` | `0` | `1` makes a `missing_from_model` finding fail the run. |

To check a package outside the first-start build, name it in
[`ENTRYPOINT_PACKAGES`](../reference/environment-variables.md#entrypoint_packages) too:

```bash
docker compose --profile lf run --rm -e ENTRYPOINT_PACKAGES="dynamic_topic_example" \
  -e SOUNDNESS_PACKAGE=dynamic_topic_example soundness-check
```

Inside the dev container, `scripts/soundness_check.sh <package> [launch-stem] [--strict]
[--duration N]` runs the same four steps. The trace lands in
`output/experiments/soundness/<package>-<launch>/<run-id>/tracing/`.

### Check a trace you already have

With a recorded run directory and a `system.json`, run the comparison alone:

```bash
lf-eval analyze output/experiments/<run-dir> \
  --system packages/lf-analysis/pubsub_example/bringup/system.json \
  --metrics topology
```

The trace must start before the nodes do. A publisher or subscription is recorded once,
when it is created, so a trace started later misses the nodes that were already
running. `<run-dir>` is a directory of the `tracer` service (it holds `ust/`) or of the
script (it holds `tracing/`). With `--fail-on-missing-edge`, `lf-eval` exits with 1 on a
`missing_from_model` finding; without it, the finding does not change the exit code.

### What it compares

| Side | Source | Taken from |
|---|---|---|
| Model | `system.json` | Each node's `publishers[]` and `subscribers[]`. |
| Run | The trace of a `ros2 launch` run | The `rcl_publisher_init` and `rcl_subscription_init` events. Each fires once, when a publisher or subscription is created, also when no message ever flows. |

Node names are matched without regard to case and separators, topic names without
regard to a leading slash. The checker compares topic endpoints; service endpoints,
action goals and QoS settings are outside its scope.

| Finding | Meaning | Severity |
|---|---|---|
| `missing_from_model` | A publisher or subscription of the run with no match in the model: a real connection the analyzer did not extract. | `SOUNDNESS_STRICT=1` and `--fail-on-missing-edge` fail on it. |
| `unobserved_in_runtime` | A connection of the model that the run never created. | Informational. The run may not have reached that code. |
| `unmatched_nodes` | A node of the run whose name matches no node of the model. | Informational. Usually a naming or remapping difference. |

Every node touches some of `/parameter_events`, `/rosout`, `/tf` and `/tf_static`, so
these are left out of `missing_from_model`. `--include-infra-topics` on
`lf-eval analyze` reports them.

A `message_filters` synchronizer that
[RCLLF-H003](../reference/diagnostic-codes.md#rcllf-h003) refuses, for example a
`Cache` fed by a `Subscriber`, is not in the model. Its topics show up as
`missing_from_model`, and these findings are real: the model lacks those connections.

[RCLLF-H004](../reference/diagnostic-codes.md#rcllf-h004) warns about a publisher or
subscription whose topic is not one plain string literal, for example
`"prefix_" + std::to_string(id)`. `dynamic_topic_example` (under
`packages/src/fixtures`) has such a publisher. The checker reports one
`missing_from_model` finding for it, and the verdict line reads
`FINDINGS: dynamic_topic_example/bringup ... topology mismatch detected`.

??? note "Topics that ROS creates for actions and lifecycle nodes"

    ROS creates some topics that no `create_publisher` call in your source names.
    `system.json` implies them, so the checker derives them per node and compares them
    like the others:

    | Class | Derived from | Topics |
    |---|---|---|
    | Action | `communication.actions[*]` (`action`, `server`, `clients`) | The server publishes, and each client subscribes to, `<action>/_action/status` and `<action>/_action/feedback`. |
    | Lifecycle | A node whose `base_class` is a lifecycle base | The node publishes `/<node>/transition_event`. |

    A `transition_event` from a node that is not a lifecycle node, or an
    `_action/status` topic on a node that is not that action's server or client, is
    reported as `missing_from_model`. A derived topic is never reported as
    `unobserved_in_runtime`, because a run that did not use an action says nothing
    about the analyzer. The lifecycle-manager node that `ros2 launch` starts
    (`launch_ros_<pid>`) is not in `system.json`; the checker skips it by name.

### Limits of the check { #soundness-limits }

- **Systems with namespaces.** The model can name one topic in two spellings, so a
  `missing_from_model` or `unobserved_in_runtime` finding in a namespaced system can
  come from the analyzer and not from the code. The shipped examples the checker runs
  on use no namespaces.
- **Only the code that ran.** A connection created on a path that the run did not
  take is not compared.

## Next steps

- [lf-eval Metrics](../reference/lf-eval-metrics.md): what each number in the summary
  means.
- [Support Matrix](../guarantees/support-matrix.md): the patterns the analyzer converts,
  warns about or refuses.
