# Check the Model Against a Real Run (Soundness Checker)

The analyzer reads your sources and can miss a real connection without reporting it:
a topic name built by string concatenation, a helper method it does not follow, or a
call wrapped in a macro. The soundness checker finds such gaps. It runs your original
launch file, records an [LTTng trace](tracing.md) of the run, and compares the
publishers and subscriptions created at run time with the ones in the analyzer's
`system.json`. The model is *sound* when it holds every connection that the running
system makes.

## Run it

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

### Options

Compose reads these environment variables (set them with `-e NAME=value`):

| Variable | Default | Meaning |
|---|---|---|
| `SOUNDNESS_PACKAGE` | `pubsub_example` | The package to check. |
| `SOUNDNESS_LAUNCH` | `bringup` | The launch file stem. |
| `SOUNDNESS_DURATION` | `20` | Seconds the launch file runs. |
| `SOUNDNESS_STRICT` | `0` | `1` makes a `missing_from_model` finding fail the run. |

To check a package outside the first-start build, name it in
[`ENTRYPOINT_PACKAGES`](../reference/docker.md) too:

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
running. `<run-dir>` is a directory of the `tracer` service (it holds `ust/`, see
[Where the trace lands](tracing.md#where-the-trace-lands)) or of the script (it holds
`tracing/`). With `--fail-on-missing-edge`, `lf-eval` exits non-zero on a
`missing_from_model` finding; without it, the finding does not change the exit code.

## What it compares

| Side | Source | Taken from |
|---|---|---|
| Model | `system.json` | Each node's `publishers[]` and `subscribers[]`. |
| Run | The trace of a `ros2 launch` run | The `rcl_publisher_init` and `rcl_subscription_init` events. Each fires once, when a publisher or subscription is created, also when no message ever flows. |

Node names are matched without regard to case and separators, topic names without
regard to a leading slash. The checker compares topic endpoints; service endpoints,
action goals and QoS settings are outside its scope.

## Findings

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

## Example: a topic name built at run time

[RCLLF-H004](../reference/diagnostic-codes.md#rcllf-h004) warns about a publisher or
subscription whose topic is not one plain string literal, for example
`"prefix_" + std::to_string(id)`. `dynamic_topic_example` (under
`packages/src/fixtures`) has such a publisher. The checker reports one
`missing_from_model` finding for it, and the verdict line reads
`FINDINGS: dynamic_topic_example/bringup ... topology mismatch detected`.

## Limits

- **Systems with namespaces.** The model can name one topic in two spellings, so a
  `missing_from_model` or `unobserved_in_runtime` finding in a namespaced system can
  come from the analyzer and not from the code. The shipped examples the checker runs
  on use no namespaces.
- **Only the code that ran.** A connection created on a path that the run did not
  take is not compared.

## Next steps

- [Support Matrix](support-matrix.md): the patterns the analyzer converts, warns about
  or refuses.
- [Diagnostic Codes](../reference/diagnostic-codes.md): every warning and refusal,
  including the QoS hazards checked at generation and at startup.
