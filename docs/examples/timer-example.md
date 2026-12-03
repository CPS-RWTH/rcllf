# Timers

<!-- doccheck page cwd=/workspace -->

`timer_example` is one node with one wall timer. Under rcllf the wall timer becomes an
LF timer with the same period and the same first tick. The `offset` setting in
`execution.yaml` moves the first tick to the start of the program.

## What the package holds

`timer_example` has one node, `TimerNode`, and no topics, services or actions.

- **Timer:** created with `create_wall_timer`, period 1 s.
- **Callback:** `timer_callback()`, which logs a counter.

## Run with stock ROS 2

The first start of the dev container builds this package:

<!-- doccheck run via=dev stop=5 -->

```bash
docker compose run --rm dev ros2 launch timer_example timer_node.launch.py
```

<!-- doccheck expect -->

```text
[timer_node-1] [INFO] [...] [timer_node]: Timer node started.
[timer_node-1] [INFO] [...] [timer_node]: Timer tick: 0
[timer_node-1] [INFO] [...] [timer_node]: Timer tick: 1
[timer_node-1] [INFO] [...] [timer_node]: Timer tick: 2
```

Tick 0 comes one period after the node starts. The next ticks follow once per second.
Stop the run with Ctrl+C.

## Run under rcllf

Inside the dev container (`docker compose run --rm dev`):

<!-- doccheck run stop=5 -->

```bash
cd packages
colcon lf --package timer_example && source install/setup.bash
ros2 lf launch timer_example timer_node
```

<!-- doccheck expect -->

```text
Launching LF-controlled system: timer_example/timer_node
  Package: lf_generated_timer_example_timernodesystem
  Launch file: lf_timernodesystem.launch.py
...
[TimerNodeSystem-1] [INFO] [...] [ros2_lf_binding]: Bound timer RID 0 (TimerNode::timer_callback, period 1000000000 ns)
[TimerNodeSystem-1] [INFO] [...] [timer_node]: Timer tick: 0
[TimerNodeSystem-1] [INFO] [...] [timer_node]: Timer tick: 1
[TimerNodeSystem-1] [INFO] [...] [timer_node]: Timer tick: 2
```

The first lines name the generated package, which rcllf names after the package and
the launch file by the
[naming rule for generated packages](../reference/cli.md#generated-package-names).
The `Bound timer RID 0` line says that the timer callback is reaction 0 (RID, the
reaction ID) of the generated program. From this line on, the LF runtime decides when
the callback runs.

## What to look at

- **The LF timer.** The generated file
  `lf-analysis/timer_example/timer_node/lf/TimerNodeSystem.lf` declares
  `timer t_timer_callback(1000 msec, 1000 msec)`. The first value is the start offset,
  the second is the period.
- **The first tick.** Tick 0 comes one second after the `Bound timer RID 0` line. This
  is the start offset. It equals the period, so the first tick comes at the same time
  as in the stock run.
- **What the analyzer read.** `lf-analysis/timer_example/timer_node/system.json` holds
  one node, `timer_node`. Its `timers` list has one entry with `period_ms` 1000.0 and
  `callback` `timer_callback`.

## Fire the first tick at the start

To fire tick 0 at the start of the program, set the start offset of the timer to 0 in
`lf-analysis/timer_example/timer_node/config/execution.yaml`:

```yaml
schema_version: 1
nodes:
  timer_node:
    timers:
      timer_callback:
        offset: 0
```

`timer_node` is the key of the node in `system.json`, and `timer_callback` is the name
of the timer's callback. Run `colcon lf --package timer_example` again. The timer now
reads `timer t_timer_callback(0, 1000 msec)`, and tick 0 follows the
`Bound timer RID 0` line at once.

## Next

- Next: [Publish and Subscribe](pubsub-example.md) adds a second node and a topic
  between the two.
- Going deeper:
  [Timer start offsets and periods](../features/execution-config.md#timer-start-offsets-and-periods)
  in the `execution.yaml` reference has every timer setting.
