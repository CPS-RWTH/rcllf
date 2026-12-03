# Sensor Fusion

`fusion_example` pairs the messages of two sensor nodes with two synchronizers. A
synchronizer is a `message_filters` object that collects messages from several topics
and calls one callback with a matching set. Under rcllf the synchronizer code runs
unmodified, and each synchronizer forms the same pairs in every run.

rcllf supports a synchronizer with

1. two inputs,
2. the ExactTime or the ApproximateTime policy,
3. both inputs published by nodes of the same system on admitted edges.

It refuses a synchronizer in any other form with
[RCLLF-H003](../reference/diagnostic-codes.md#rcllf-h003). The
[Support Matrix](../features/support-matrix.md) lists the forms.

## What the package holds { #pattern }

**Sensor nodes** (`SensorANode`, `SensorBNode`):

- `SensorANode` publishes `custom_interfaces::msg::SensorData` on `fusion/a` every 30 ms.
- `SensorBNode` publishes on `fusion/b` every 50 ms.
- Each message carries a counter (`a_seq`, `b_seq`) and a stamp read from the node
  clock.

**Fusion nodes** (`ExactFusionNode`, `ApproxFusionNode`):

- Each has two `message_filters::Subscriber` members, one on `fusion/a` and one on
  `fusion/b`.
- `ExactFusionNode` uses an `ExactTime` synchronizer, which pairs two messages with
  equal stamps. It publishes each pair on `fusion/exact_pairs`.
- `ApproxFusionNode` uses an `ApproximateTime` synchronizer, which pairs two messages
  with close stamps. It publishes on `fusion/approx_pairs`.

<a id="communication"></a>

```text
SensorANode --[fusion/a: SensorData]--> ExactFusionNode  --[fusion/exact_pairs]-->
SensorBNode --[fusion/b: SensorData]--> ApproxFusionNode --[fusion/approx_pairs]-->
```

## Run with stock ROS 2 { #run }

The first start of the dev container builds this package:

```bash
docker compose run --rm dev ros2 launch fusion_example bringup.launch.py
```

```text
[approx_fusion_node-4] [INFO] [...] [approx_fusion_node]: PAIR approx a_seq=1 a_ns=1796221179611163094 b_seq=0 b_ns=1796221179601788678
[approx_fusion_node-4] [INFO] [...] [approx_fusion_node]: PAIR approx a_seq=2 a_ns=1796221179641167477 b_seq=1 b_ns=1796221179651780261
[approx_fusion_node-4] [INFO] [...] [approx_fusion_node]: PAIR approx a_seq=4 a_ns=1796221179701164384 b_seq=2 b_ns=1796221179701791023
```

The run prints `PAIR approx` lines only. `a_ns` and `b_ns` are the stamps of the two
messages in nanoseconds. Each sensor reads its stamp from the wall clock, so the stamps
of two messages are never equal, and the ExactTime synchronizer forms no pair. In the
third line the two stamps differ by 0.6 ms.

## Run under rcllf

Inside the dev container (`docker compose run --rm dev`):

```bash
cd packages && source install/setup.bash
colcon lf --package fusion_example && source install/setup.bash
ros2 lf launch fusion_example bringup
```

```text
[Bringup-1] [INFO] [...] [approx_fusion_node]: PAIR approx a_seq=1 a_ns=1796221256161297357 b_seq=0 b_ns=1796221256151297357
[Bringup-1] [INFO] [...] [approx_fusion_node]: PAIR approx a_seq=2 a_ns=1796221256191297357 b_seq=1 b_ns=1796221256201297357
[Bringup-1] [INFO] [...] [approx_fusion_node]: PAIR approx a_seq=4 a_ns=1796221256251297357 b_seq=2 b_ns=1796221256251297357
[Bringup-1] [INFO] [...] [exact_fusion_node]: PAIR exact a_seq=4 a_ns=1796221256251297357 b_seq=2 b_ns=1796221256251297357
```

Under rcllf the node clock shows logical time, so the stamps are logical times. Sensor
A publishes every 30 ms and sensor B every 50 ms. Their stamps are equal every 150 ms,
and the ExactTime synchronizer forms a pair each time: `a_seq=4` with `b_seq=2`, then
`a_seq=9` with `b_seq=5`, and so on.

## What to look at { #what-the-extractor-finds }

- **What is repeatable.** The pairs that each fusion node forms are the same in every
  run. Two rcllf runs gave the same `a_seq` and `b_seq` in every `PAIR exact` and
  every `PAIR approx` line.
- **What is not repeatable.** When both fusion nodes form a pair at the same logical
  time, the order of their two log lines can change from run to run. The two nodes
  exchange no messages, so LF may run them at the same time on different threads.
  The [order guarantee](../design/time-and-coordination.md#three-kinds-of-determinism)
  covers callbacks that a connection links. With
  [`workers: 1`](../features/execution-config.md#workers) in `execution.yaml` the
  program runs them one after the other.
- **Where the pair callback runs.** Each fusion node has two subscriptions, one for
  each input. The synchronizer calls the pair callback while one of them handles the
  message that completes a pair. The pair callback therefore runs inside the reaction
  of that subscription.
- **Launch files that are not systems.** The package has two launch files that start
  one fusion node alone. They carry the
  [marker line](../reference/cli.md#colcon-lf-all-in-one) `# rcllf: not-a-system`, so
  the Analyze step skips them. The same line skips a helper launch file of your own.
  The summary at the end of `colcon lf` lists the skipped files:

    ```text
    System                                       Generation              Built  Reason
    fusion_example/bringup                       generated               yes
    fusion_example/sensor_a_node                 generated               yes
    fusion_example/sensor_b_node                 generated               yes
    fusion_example/approx_fusion_node.launch.py  skipped (not-a-system)  no     marked rcllf: not-a-system
    fusion_example/exact_fusion_node.launch.py   skipped (not-a-system)  no     marked rcllf: not-a-system
    ```

## Next

- Next: [A Multi-Package System](system-bringup.md) combines the launch files of four
  examples into one launch tree.
- Going deeper:
  [message_filters Synchronizers](../features/message-filters.md) states what is
  guaranteed for a synchronizer and how it is checked.
