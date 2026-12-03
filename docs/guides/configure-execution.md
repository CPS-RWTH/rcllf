# Configure Execution

<!-- doccheck page cwd=/workspace/packages -->

Every generated system has a file `execution.yaml` that sets how it runs. In the steps
below you edit it for two bundled examples: you move the first tick of a timer, fix the
number of threads, change a setting of one subscription, override that setting for one
run and undo it. For each change you see where it lands in the generated program and
how to check it.

Run the commands in the dev container (`docker compose run --rm dev`), in
`/workspace/packages`.

## 1. Generate the system and find the file

<!-- doccheck run -->

```bash
colcon lf --package timer_example --timeout "3 sec"
```

`--timeout "3 sec"` makes the generated program stop after 3 s of logical time. The
second step of the pipeline, Configure, writes the configuration files next to the
analysis:

<!-- doccheck expect -->

```text
============================================================
Step 2/4: colcon lf-configure (scaffold)
============================================================
==> package 'timer_example': 1 analysis [timer_node]
--- /workspace/packages/lf-analysis/timer_example/timer_node/system.json ---
  -> /workspace/packages/lf-analysis/timer_example/timer_node/config/execution.reference.yaml
```

<!-- doccheck run -->

```bash
ls lf-analysis/timer_example/timer_node/config/
cat lf-analysis/timer_example/timer_node/config/execution.yaml
```

<!-- doccheck expect exact -->

```text
execution.reference.yaml
execution.yaml
```

<!-- doccheck expect exact -->

```yaml
schema_version: 1
# See execution.reference.yaml (regenerated every `colcon lf-configure` run) for every
# node/subscription and its effective default. This file is sparse: only keys you
# set here override the built-in default. Presence = set, absence = inherit.
defaults: {}
nodes: {}
subscriptions: {}
acknowledged_hazards: []
```

`execution.yaml` is the file you edit. It starts empty, so every value is the built-in
default. `execution.reference.yaml` lists every node and subscription of the system
with its current value and is rewritten on every run.

## 2. Run it unchanged

<!-- doccheck run -->

```bash
ros2 lf launch timer_example timer_node
```

<!-- doccheck expect -->

```text
[TimerNodeSystem-1] [INFO] [1796131416.833772700] [timer_node]: Timer tick: 0
[TimerNodeSystem-1] [INFO] [1796131417.833571585] [timer_node]: Timer tick: 1
[TimerNodeSystem-1] [INFO] [1796131418.833518289] [timer_node]: Timer tick: 2
[TimerNodeSystem-1] ---- Start execution on Tue Dec 01 13:23:35 2026 ---- plus 833186517 nanoseconds
[TimerNodeSystem-1] ---- Elapsed logical time (in nsec): 3,000,000,000
[TimerNodeSystem-1] ---- Elapsed physical time (in nsec): 3,000,895,581
```

The node creates a 1 s wall timer. Under rcllf it is an LF timer. Its first tick comes
one second after the start, as in a stock run, and the next ticks follow every second.
The program stops at a logical time of 3 s. The tick at 3 s still runs, so the timer
ticks three times. The generated program shows the timer:

<!-- doccheck run -->

```bash
grep -nE "workers|timeout:|timer t_" \
  lf-generated/lf_generated_timer_example_timernodesystem/lf/TimerNodeSystem.lf
```

<!-- doccheck expect exact -->

```text
4:    timeout: 3 sec,
38:    timer t_timer_callback(1000 msec, 1000 msec)
```

The two values of the timer are the time of the first tick and the period.

## 3. Change the file

Replace `execution.yaml` with:

<!-- doccheck write path=lf-analysis/timer_example/timer_node/config/execution.yaml -->

```yaml
schema_version: 1
defaults:
  workers: 2
nodes:
  timer_node:
    timers:
      timer_callback:
        offset: "1500 msec"
```

`workers` fixes the number of threads on which the LF runtime runs callbacks. Without
it the runtime picks a number from the host's cores, so the same program runs with a
different number of threads on another machine. `workers: 1` runs all callbacks one
after the other.

`timers` moves the first tick of the timer `timer_callback` of node `timer_node` to
1.5 s after the start. The node name and the timer name come from
`execution.reference.yaml`.

## 4. Regenerate and check

<!-- doccheck run -->

```bash
colcon lf --package timer_example --timeout "3 sec"
grep -nE "workers|timeout:|timer t_" \
  lf-generated/lf_generated_timer_example_timernodesystem/lf/TimerNodeSystem.lf
```

<!-- doccheck expect -->

```text
4:    workers: 2,
5:    timeout: 3 sec,
39:    timer t_timer_callback(1500 msec, 1000 msec)
```

Both keys are built into the generated program, so a change needs a new `colcon lf`
run, and the generated `.lf` file is where to check them.

## 5. Run it again

<!-- doccheck run -->

```bash
ros2 lf launch timer_example timer_node
```

<!-- doccheck expect -->

```text
[TimerNodeSystem-1] [INFO] [1795774022.423780561] [timer_node]: Timer tick: 0
[TimerNodeSystem-1] [INFO] [1795774023.423667387] [timer_node]: Timer tick: 1
[TimerNodeSystem-1] ---- Start execution on Fri Nov 27 10:07:00 2026 ---- plus 923390796 nanoseconds
[TimerNodeSystem-1] ---- Elapsed logical time (in nsec): 3,000,000,000
[TimerNodeSystem-1] ---- Elapsed physical time (in nsec): 3,000,456,474
```

The program starts at 10:07:00.923. The first tick comes 1.5 s later and the second
one 1 s after that. The third tick would come at 3.5 s, after the stop at 3 s, so the
timer ticks twice.

A name the node does not have is refused before anything is built. Write a file
`/tmp/bad.yaml` in which the timer is spelled `tick`:

<!-- doccheck write path=/tmp/bad.yaml -->

```yaml
schema_version: 1
nodes:
  timer_node:
    timers:
      tick:
        offset: "5 msec"
```

<!-- doccheck run rc=1 -->

```bash
colcon lf-generate --package timer_example --exec-config /tmp/bad.yaml
```

<!-- doccheck expect -->

```text
  Error: invalid execution config: /tmp/bad.yaml: nodes.'timer_node'.timers.'tick': no timer named 'tick' on 'timer_node' (known timers: timer_callback)

==> 1/1 system(s) failed
```

`--exec-config` reads another file in place of the `execution.yaml` next to the
analysis. The message names the file, the key and the timers the node has.

## 6. Change a setting of one subscription

Settings under `subscriptions:` apply to one subscription of one node, such as the
*take mode* of the `sensor_data` subscription in `pubsub_example`. When a subscriber's
callback is due, rcllf takes its message from DDS. The take mode says what rcllf does
when it does not know how many messages to expect. With `skip`, the default, the take
goes on without a message that has not arrived. With `block` it waits up to
`maxwait_ms` milliseconds for it.

Analyze the package and write its configuration files:

<!-- doccheck run -->

```bash
colcon lf-analyze --package pubsub_example
colcon lf-configure --package pubsub_example
```

Each launch file of the package has its own `execution.yaml`. Replace the one of
`bringup.launch.py`, `lf-analysis/pubsub_example/bringup/config/execution.yaml`, with:

<!-- doccheck write path=lf-analysis/pubsub_example/bringup/config/execution.yaml -->

```yaml
schema_version: 1
subscriptions:
  subscriber_node:
    sensor_data:
      take_mode: block
      maxwait_ms: 50
```

Check the resolved values before you generate:

<!-- doccheck run -->

```bash
colcon lf-configure --package pubsub_example --show
```

<!-- doccheck expect -->

```text
--- /workspace/packages/lf-analysis/pubsub_example/bringup/system.json ---
  Resolved effective policy (post-merge, pre-env), each value with its layer:
    defaults:
      take_mode: "skip"  <- built-in
      take_timeout_ms: 100  <- built-in
    SubscriberNode.sensor_data:
      take_mode: "block"  <- user /workspace/packages/lf-analysis/pubsub_example/bringup/config/execution.yaml (subscriptions)
      take_timeout_ms: 50  <- user /workspace/packages/lf-analysis/pubsub_example/bringup/config/execution.yaml (subscriptions)
    external_topics: []
    acknowledged_hazards: []
```

Each value is followed by the layer that set it: `built-in` for a default, or `user`
with the file and the scope for a value from your `execution.yaml`. `pre-env` in the
first line means that the listing shows the values before the environment variables
`ROS2_LF_TAKE_MODE` and `ROS2_LF_MAXWAIT_MS` are applied. `take_timeout_ms` is the name
the generated files use for `maxwait_ms`.

`--show` lists the settings the program reads at startup: the subscription settings
and the two lists `external_topics` and `acknowledged_hazards`. Settings that are built
into the program, such as `workers` and the timer of step 3, are checked in the
generated `.lf` file, as in step 4.

<!-- doccheck run -->

```bash
colcon lf --package pubsub_example --timeout "3 sec"
ros2 lf launch pubsub_example bringup
```

<!-- doccheck expect -->

```text
[Bringup-1] [INFO] [1796221438.301604182] [ros2_lf_binding]: Bound subscription RID 1 (SubscriberNode::topic_callback, topic 'sensor_data', resolved '/sensor_data', take_mode=block timeout_ms=50)
[Bringup-1] [INFO] [1796221438.801588641] [publisher_node]: Publishing: temp=20.0, humidity=40.0, pressure=1013.0
[Bringup-1] [INFO] [1796221438.803093259] [subscriber_node]: I heard: temp=20.0, humidity=40.0, pressure=1013.0
```

The `Bound subscription` line shows the values the subscription runs with,
`take_mode=block timeout_ms=50`. The publisher sends six messages in 3 s and the
subscriber hears all six, as without the setting: `sensor_data` is an admitted edge
inside one process, so each message is already there when the callback runs. The two
settings act where a message can still be on its way when the callback runs, which is
on a topic that rcllf does not admit and on a connection between two processes. There
they decide what the callback gets when a message is
[late or missing](../features/missing-messages.md).

## 7. Override for one run

[`ROS2_LF_TAKE_MODE`](../reference/environment-variables.md#ros2_lf_take_mode) and
[`ROS2_LF_MAXWAIT_MS`](../reference/environment-variables.md#ros2_lf_maxwait_ms)
override the file for one run, without a new `colcon lf` run. They apply to every
subscription of the system at once:

<!-- doccheck run -->

```bash
ROS2_LF_TAKE_MODE=skip ros2 lf launch pubsub_example bringup
```

<!-- doccheck expect -->

```text
[Bringup-1] [WARN] [1795774121.412737127] [ros2_lf_binding]: ROS2_LF_TAKE_MODE=skip overrides take_mode for 1 of 1 configured subscription(s), not for the defaults, which already match
```

The `WARN` line counts the subscriptions whose setting the variable changed.

## 8. Undo

Delete the file and run `colcon lf-configure` again. It writes a new empty file:

<!-- doccheck run -->

```bash
rm lf-analysis/pubsub_example/bringup/config/execution.yaml
colcon lf-configure --package pubsub_example
```

<!-- doccheck expect -->

```text
--- /workspace/packages/lf-analysis/pubsub_example/bringup/system.json ---
  -> /workspace/packages/lf-analysis/pubsub_example/bringup/config/execution.yaml (created)
  -> /workspace/packages/lf-analysis/pubsub_example/bringup/config/execution.reference.yaml
```

Run `colcon lf --package pubsub_example` again to build the program without the
change.

## Keep a setting with the package

`lf-analysis/` is build output. A setting that belongs to the package goes into the
package source, as `<package>/lf/<launch stem>.execution.yaml`. The main case is a
topic whose messages come from outside the system, which the package declares under
`external_topics`, as `pubsub_example/lf/subscriber_node.execution.yaml` does.

Both files apply. Where both set the same key at the same scope, the file in
`lf-analysis/` wins. The [layer rules](../features/execution-config.md#layers) cover a
key set at different scopes in the two files and the lists that merge.

## Where to go next

The [`execution.yaml` reference](../features/execution-config.md) lists every key with
its default. For the rest, choose by what you need:

- **A callback gets no message or an old one.**
  [Publication Correspondence](../features/correspondence.md) says on which topics a
  callback receives exactly the message that was published for it, and
  [Missing Messages](../features/missing-messages.md) what happens when a message is
  late or lost.
- **The system must run as several processes or on several machines.**
  [Run as Several Processes (Federation)](../features/federation.md).
- **Test runs should be faster than real time.**
  [Fast Mode](../features/fast-mode.md).
- **A node fuses several inputs or looks up transforms.**
  [message_filters Synchronizers](../features/message-filters.md),
  [BoundedNearestToAnchor Synchronizer](../features/bna-synchronizer.md) and
  [tf2 Lookups](../features/tf2.md).
- **Something failed.** [Troubleshooting](../reference/troubleshooting.md).
