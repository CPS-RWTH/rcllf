# fanin_order_example

Two instances of one publisher class write one topic, and one subscriber reads
it. Stock ROS 2 delivers the two streams in the order the samples happen to
arrive. Under rcllf the two edges form one fan-in group, and the delivery order
follows from the program alone. The [Quickstart](../../../docs/getting-started/index.md#4-two-publishers-one-subscriber)
runs it both ways.

## The graph

| Node | Executable | Does |
|---|---|---|
| `gg_pub_a` (`pub_id: a`) | `gg_publisher` | publishes `"a:<seq>"` on `/cmd` every 20 ms, seq from 0 |
| `gg_pub_b` (`pub_id: b`) | `gg_publisher` | the same class, publishes `"b:<seq>"` |
| `gg_sub` | `gg_subscriber` | subscribes to `/cmd` (KEEP_LAST 10) and logs every delivery |

- `launch/gg.launch.py` starts the three nodes, three processes under stock ROS 2.
- `lf/gg.execution.yaml` sets the correspondence delay of `/cmd` to d = 5 ms.
  `colcon lf-generate` reads it from the package, no flag needed.
- `lf/gg_offset.execution.yaml` is the offset variant: passed as `--exec-config`, it
  layers over `gg.execution.yaml` value by value and starts the timer of `gg_pub_a`
  10 ms later.

The period is a literal in `src/gg_publisher.cpp`, so the analyzer reads it. A
period from a parameter is not analyzed.

## The delivery order under rcllf

Both edges into `gg_sub` have the same delay, so they are admitted as one fan-in
group: one reader, one drain, one delivery order. A sample published at tag `t`
is released at `t + d` (at the next microstep of `t` when d = 0). The group
delivers by release tag, then by rank, then in publication order. The rank of a
publisher is the position of its instance name in the lexicographic order of the
group's instance names: `gg_pub_a` has rank 0, `gg_pub_b` rank 1.

So both publishers tick at the same tags and the subscriber gets
`a0 b0 a1 b1 ...` in every run. With `gg_offset.execution.yaml` the tags differ and
decide the order, not the rank: `b0 a0 b1 a1 ...`.

## Logs

Every publish logs `gg_tx {"pub":"a","seq":0,"steady_ns":...}` and every delivery
logs `gg_rx {"i":0,"pub":"a","seq":0,"steady_ns":...}` to the ROS log. With
`GG_LOG_DIR` set, every node also writes these JSON lines to
`<GG_LOG_DIR>/<node name>.jsonl`.

## Start skew

`gg_publisher` sleeps `start_delay_ms` (parameter, integer ms) in its constructor
before it creates its timer. The default of the parameter comes from the
environment, `GG_START_DELAY_MS="gg_pub_a=12,gg_pub_b=31"`, else 0. The
environment reaches the stock launch and the generated rcllf programs alike, while
rcllf fixes node parameters when it generates the program.

## Run it

```bash
cd packages
ros2 launch fanin_order_example gg.launch.py                 # stock ROS 2
colcon lf --package fanin_order_example                      # analyze, generate, build
ros2 launch lf_generated_fanin_order_example_gg lf_gg.launch.py
```

One federate per node (centralized coordination, with the RTI):

```bash
colcon lf-analyze --package fanin_order_example --launch-file gg.launch.py
colcon lf-generate --package fanin_order_example --federate per-node
colcon lf-build --package fanin_order_example
ros2 launch lf_generated_fanin_order_example_gg_federated lf_gg_federated.launch.py
```

The launch starts the RTI on `RTI_PORT` (default 15045). Ranks are fixed before
the program is split, so every federate orders the group the same way.

## Fan-in at two microsteps

`launch/gg_relay.launch.py` is the d = 0 variant in which the two writers of
`/cmd` publish at different microsteps of one time:

| Node | Executable | Does |
|---|---|---|
| `gg_tick` | `gg_tick` | publishes `"tick:<seq>"` on `/tick` every 20 ms |
| `gg_pub_a` (`pub_id: a`) | `gg_relay` | republishes every `/tick` sample as `"a:<seq>"` on `/cmd`, from its subscription callback |
| `gg_pub_b` (`pub_id: b`) | `gg_publisher` | publishes `"b:<seq>"` on `/cmd` from its own 20 ms timer |
| `gg_sub` | `gg_subscriber` | as above |

`lf/gg_relay.execution.yaml` sets d = 0 on both topics. At a tag `(t, 0)` both
timers fire; `gg_pub_b` publishes at `(t, 0)`, `gg_pub_a` gets the `/tick` sample at
`(t, 1)` and publishes then. The fan-in group releases b at `(t, 1)` and a at
`(t, 2)`, so `gg_sub` gets `b0 a0 b1 a1 ...`: the release tag decides, not the
rank (`gg_pub_a` is rank 0).

`config/gg_relay_2host.federation.yaml` puts `gg_sub` alone on `host_b`, so both
`/cmd` edges cross the federate boundary at d = 0, the default:

```bash
colcon lf-analyze --package fanin_order_example
colcon lf-generate \
  --system-json lf-analysis/fanin_order_example/gg_relay/system.json \
  --federate src/fanin_order_example/config/gg_relay_2host.federation.yaml
```

The two-federate program must deliver the same sequence as the one-process
program.


The rule and its limits:
[Several publishers into one subscription](../../../docs/design/time-and-coordination.md#several-publishers-into-one-subscription).
