# Parameters

`parameter_example` is one node with four parameters, whose values the launch file
loads from a YAML file. Under rcllf the node gets the same values, because the
generated launch file passes the same parameter files. `ros2 param set` changes a
parameter while the generated program runs.

## What the package holds

- **Parameters:** `robot_name` (string), `max_speed` (double), `update_rate` (int),
  `debug_mode` (bool).
- **Config:** the launch file loads `config/params.yaml`.
- **Change callback:** a callback registered with `add_on_set_parameters_callback`
  logs each new value.
- **Timer:** every second the node logs the robot name and maximum speed.

## Run with stock ROS 2

The default container start builds only the examples marked "yes" in the
[overview](index.md). Select this package with `ENTRYPOINT_PACKAGES`:

```bash
docker compose run --rm -e ENTRYPOINT_PACKAGES="parameter_example" dev \
  ros2 launch parameter_example parameter_node.launch.py
```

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

## Run under rcllf

Start the dev container with the same selection and without the `ros2 launch` line.
Inside it:

```bash
cd packages
colcon lf --package parameter_example && source install/setup.bash
ros2 lf launch parameter_example parameter_node
```

The package has five launch files, so `colcon lf` generates five programs.
`ros2 lf launch` starts the one for `parameter_node.launch.py`:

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

The program prints the same values as the stock run.

## Change a parameter at run time

While the program runs, set a parameter from a second shell in the same container:

```bash
ros2 param set /parameter_node max_speed 3.0
```

```text
Set parameter successful
```

The program logs the change, and the next tick prints the new value:

```text
[ParameterNodeSystem-1] [INFO] [...] [parameter_node]: Robot: ros2_lf_robot, Max speed: 2.500000
[ParameterNodeSystem-1] [INFO] [...] [parameter_node]: Parameter changed: max_speed = 3.000000
[ParameterNodeSystem-1] [INFO] [...] [parameter_node]: Robot: ros2_lf_robot, Max speed: 3.000000
```

The request comes from outside the program. rcllf gives it a logical time from the
wall clock at the moment it arrives and runs the change callback as a reaction at that
logical time. The time of the change therefore differs from run to run. The order
stays fixed: every callback at a later logical time sees the new value.

## What to look at

- **The values come from the YAML file.** Both runs print `ros2_lf_robot`, the value
  in `config/params.yaml`.
- **What the analyzer read.** In
  `lf-analysis/parameter_example/parameter_node/system.json` the node's `parameters`
  list has the four parameters with name, type and default. The top-level
  `parameter_files` entry holds the parsed content of `config/params.yaml`.
- **The other four launch files.** `headerless_params`, `inline_override`,
  `precedence` and `wildcard_scope` combine several parameter files and inline values.
  Each node gets the values it gets under `ros2 launch`. A later file in the
  `parameters=[...]` list wins over an earlier one. A section with the node's name
  wins over a `/**` section. A file applies only to the nodes it is passed to.

## Next

- Next: [Services](service-example.md) adds a request from one node and a response
  from another.
- Going deeper: the
  [Resolved Configuration Model](../reference/resolved-model.md) lists, for every
  node, each parameter value and the file it came from.
