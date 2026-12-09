# Timers, Topics, Parameters

<!-- doccheck page cwd=/workspace -->

Run three small packages as stock ROS 2 and under rcllf: a node with a wall timer, two
nodes joined by a topic, and a node that loads its parameters from a file. Each run
shows what rcllf makes of one ROS 2 construct.

Run the commands in the dev container (`docker compose run --rm dev`), from the colcon
workspace:

<!-- doccheck run -->

```bash
cd packages && source install/setup.bash
```

The first start of the dev container builds `timer_example` and `pubsub_example`. Stop
each run with Ctrl-C.

## Timers: `timer_example` { #timer_example }

`timer_example` has one node, `TimerNode`, and no topics, services or actions. The node
creates one timer with `create_wall_timer` and a period of 1 s. The timer's callback,
`timer_callback()`, logs a counter. Under rcllf the wall timer becomes an LF timer with
the same period and the same first tick.

### Run as stock ROS 2

<!-- doccheck run stop=5 -->

```bash
ros2 launch timer_example timer_node.launch.py
```

<!-- doccheck expect -->

```text
[timer_node-1] [INFO] [...] [timer_node]: Timer node started.
[timer_node-1] [INFO] [...] [timer_node]: Timer tick: 0
[timer_node-1] [INFO] [...] [timer_node]: Timer tick: 1
[timer_node-1] [INFO] [...] [timer_node]: Timer tick: 2
```

Tick 0 comes one period after the node starts. The next ticks follow once per second.

### Run under rcllf

<!-- doccheck run stop=5 -->

```bash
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

- **The generated package.** The first lines name it. rcllf builds the name from the
  package and the launch file by the
  [naming rule for generated packages](../reference/cli.md#generated-package-names).
- **The `Bound` line.** The timer callback is reaction 0 of the generated program. RID
  is the reaction ID. From this line on, the LF runtime decides when the callback
  runs.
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

### Fire the first tick at the start

The `offset` setting in `execution.yaml` moves the first tick. To fire tick 0 at the
start of the program, set the start offset of the timer to 0 in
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
[Timer start offsets and periods](../reference/execution-yaml.md#timer-start-offsets-and-periods)
lists every timer setting.

## Publish and subscribe: `pubsub_example` { #pubsub_example }

`pubsub_example` sends a message from one node to another over a topic. Under rcllf
the subscriber's callback runs once for every publish, at the logical time of that
publish and with the message of that publish.

- **Publisher node** `PublisherNode`: a 500 ms timer whose callback publishes a
  `custom_interfaces/msg/SensorData` message on `sensor_data`.
- **Subscriber node** `SubscriberNode`: a subscription on `sensor_data` whose callback
  logs the values.

### Run as stock ROS 2

<!-- doccheck run stop=6 -->

```bash
ros2 launch pubsub_example bringup.launch.py
```

<!-- doccheck expect -->

```text
[publisher_node-1] [INFO] [...] [publisher_node]: Publishing: temp=20.0, humidity=40.0, pressure=1013.0
[subscriber_node-2] [INFO] [...] [subscriber_node]: I heard: temp=20.0, humidity=40.0, pressure=1013.0
```

### Run under rcllf

<!-- doccheck run stop=8 -->

```bash
colcon lf --package pubsub_example && source install/setup.bash
ros2 lf launch pubsub_example bringup
```

<!-- doccheck expect -->

```text
[Bringup-1] [INFO] [...] [publisher_node]: Publishing: temp=20.0, humidity=40.0, pressure=1013.0
[Bringup-1] [INFO] [...] [subscriber_node]: I heard: temp=20.0, humidity=40.0, pressure=1013.0
[Bringup-1] [INFO] [...] [publisher_node]: Publishing: temp=21.0, humidity=41.0, pressure=1014.0
[Bringup-1] [INFO] [...] [subscriber_node]: I heard: temp=21.0, humidity=41.0, pressure=1014.0
```

Both nodes run in one process, `Bringup-1`, and every `Publishing` is followed by its
`I heard`. The [Quickstart](../start/quickstart.md#3-run-it-under-rcllf) reads the rest
of this log line by line. [Your First LF Run](first-run.md) runs the conversion steps
one at a time on this package and opens `system.json` and the generated LF program.
[Message delivery](../guarantees/delivery.md) says on which topics a callback receives
exactly the message of each publish.

### The other launch files

The package has four launch files, so `colcon lf --package pubsub_example` generates
four programs:

| Launch file | What it starts |
|---|---|
| `bringup.launch.py` | both nodes |
| `publisher_node.launch.py` | the publisher alone |
| `subscriber_node.launch.py` | the subscriber alone |
| `long_names.launch.py` | both nodes, under names of more than 40 characters |

## Parameters: `parameter_example` { #parameter_example }

`parameter_example` is one node with four parameters, whose values the launch file
loads from a YAML file. Under rcllf the node gets the same values, because the
generated launch file passes the same parameter files. `ros2 param set` changes a
parameter while the generated program runs.

- **Parameters:** `robot_name` (string), `max_speed` (double), `update_rate` (int),
  `debug_mode` (bool).
- **Config:** the launch file loads `config/params.yaml`.
- **Change callback:** a callback registered with `add_on_set_parameters_callback`
  logs each new value.
- **Timer:** every second the node logs the robot name and maximum speed.

The first start of the dev container does not build this package. Leave the container
and start it again with the package selected:

<!-- doccheck skip reason=host -->

```bash
docker compose run --rm -e ENTRYPOINT_PACKAGES="parameter_example" dev
```

In the new shell, go to `packages/` and source the workspace as at the top of this
page.

### Run as stock ROS 2

<!-- doccheck run stop=5 -->

```bash
ros2 launch parameter_example parameter_node.launch.py
```

<!-- doccheck expect -->

```text
[parameter_node-1] [INFO] [...] [parameter_node]: robot_name: ros2_lf_robot
[parameter_node-1] [INFO] [...] [parameter_node]: max_speed: 2.500000
[parameter_node-1] [INFO] [...] [parameter_node]: update_rate: 20
[parameter_node-1] [INFO] [...] [parameter_node]: debug_mode: true
[parameter_node-1] [INFO] [...] [parameter_node]: Parameter node started.
[parameter_node-1] [INFO] [...] [parameter_node]: Robot: ros2_lf_robot, Max speed: 2.500000
[parameter_node-1] [INFO] [...] [parameter_node]: Robot: ros2_lf_robot, Max speed: 2.500000
```

The node prints the values it loaded from `params.yaml`, then one line per second.

### Run under rcllf

<!-- doccheck run stop=5 -->

```bash
colcon lf --package parameter_example && source install/setup.bash
ros2 lf launch parameter_example parameter_node
```

The package has five launch files, so `colcon lf` generates five programs.
`ros2 lf launch` starts the one for `parameter_node.launch.py`:

<!-- doccheck expect -->

```text
Launching LF-controlled system: parameter_example/parameter_node
  Package: lf_generated_parameter_example_parameternodesystem
  Launch file: lf_parameternodesystem.launch.py
...
[ParameterNodeSystem-1] [INFO] [...] [parameter_node]: robot_name: ros2_lf_robot
[ParameterNodeSystem-1] [INFO] [...] [parameter_node]: max_speed: 2.500000
[ParameterNodeSystem-1] [INFO] [...] [parameter_node]: update_rate: 20
[ParameterNodeSystem-1] [INFO] [...] [parameter_node]: debug_mode: true
[ParameterNodeSystem-1] [INFO] [...] [parameter_node]: Parameter node started.
[ParameterNodeSystem-1] [INFO] [...] [ros2_lf_binding]: Bound timer RID 0 (ParameterNode::timer_callback, period 1000000000 ns)
[ParameterNodeSystem-1] [INFO] [...] [parameter_node]: Robot: ros2_lf_robot, Max speed: 2.500000
[ParameterNodeSystem-1] [INFO] [...] [parameter_node]: Robot: ros2_lf_robot, Max speed: 2.500000
```

The program prints the same values as the stock run: `ros2_lf_robot` is the value in
`config/params.yaml`.

- **What the analyzer read.** In
  `lf-analysis/parameter_example/parameter_node/system.json` the node's `parameters`
  list has the four parameters with name, type and default. The top-level
  `parameter_files` entry holds the parsed content of `config/params.yaml`.
- **Where each value came from.** The
  [resolved configuration model](https://github.com/CPS-RWTH/rcllf/blob/main/docs/internals/resolved-model.md)
  lists, for every node, each parameter value and the file it came from.

### Change a parameter at run time

While the program runs, set a parameter from a second shell in the same container with
`ros2 param set /parameter_node max_speed 3.0`. The command prints
`Set parameter successful`. The program logs the change, and the next tick prints the
new value:

```text
[ParameterNodeSystem-1] [INFO] [...] [parameter_node]: Robot: ros2_lf_robot, Max speed: 2.500000
[ParameterNodeSystem-1] [INFO] [...] [parameter_node]: Parameter changed: max_speed = 3.000000
[ParameterNodeSystem-1] [INFO] [...] [parameter_node]: Robot: ros2_lf_robot, Max speed: 3.000000
```

The request comes from outside the program. rcllf gives it a logical time from the
wall clock at the moment it arrives and runs the change callback as a reaction at that
logical time. The time of the change therefore differs from run to run. The order
stays fixed: every callback at a later logical time sees the new value.

### Several parameter files

The other four launch files, `headerless_params`, `inline_override`, `precedence` and
`wildcard_scope`, combine several parameter files and inline values. Each node gets
the values it gets under `ros2 launch`:

- A later file in the `parameters=[...]` list wins over an earlier one.
- A section with the node's name wins over a `/**` section.
- A file applies only to the nodes it is passed to.

## Next

[Services and Actions](services-and-actions.md) adds a request from one node and a
response from another.
