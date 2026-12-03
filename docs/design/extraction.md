# What the Analyzer Reads

[`colcon lf-analyze`](../reference/cli.md#colcon-lf-analyze) reads a ROS 2 package
without running it: the launch files, the C++ source of the nodes and the CMake files.
From them it writes `system.json`, the model of nodes, callbacks and connections that
the later steps use. What the analyzer records from each source decides which code
converts, and each pattern it cannot see has a hazard code.

## What it writes

Each launch file gets its own folder under `packages/lf-analysis/<package>/`. The
folder holds these files.

- `system.json`, the model of the whole system, with the fields listed in the
  [Data Model reference](../reference/data-model.md).
- One JSON file per node under `nodes/`.
- The launch graph as `launch/launch_graph.json` and `launch/launch_graph.svg`.
- The [graphs of the system](../features/visualizations.md) under `viz/`, as SVG and as
  PDF, or in one format with `--format svg` or `--format pdf`. `colcon lf-analyze` run
  on its own draws them; `colcon lf` skips them and writes the launch graph alone.

## What it reads

### Launch files

The analyzer reads Python, XML and YAML launch files through the ROS 2 launch library.
The library gives the same launch description for all three formats. The analyzer
walks this description and records the following.

- Node declarations with package, executable, namespace and parameters.
- Included launch files, resolved recursively.
- Launch arguments with their defaults and choices.
- Group actions with `PushRosNamespace`, and the conditions `IfCondition` and
  `UnlessCondition`.
- Remappings and references to parameter files.
- Containers for composable nodes with the components they load.

### Node sources

The analyzer parses the C++ source with libclang, using the `compile_commands.json` of
the package. From each node class it records the following.

- The triggers: wall timers, subscriptions, service servers and action servers.
- The resources: publishers, service clients and action clients.
- The callbacks behind them, with function name, parameter types and the member
  variables each callback reads and writes.
- The callback group of each callback (`MutuallyExclusive` or `Reentrant`), also when
  the group is passed through `SubscriptionOptions`.
- Declared parameters with type and default, and a registered
  `on_set_parameters_callback`.
- `rclcpp_lifecycle::LifecycleNode` classes with their transition callbacks.
- Component registration through `RCLCPP_COMPONENTS_REGISTER_NODE`.

### Connections

The analyzer matches publishers to subscriptions, service servers to clients and
action servers to clients across all nodes. It resolves absolute and relative names
with their namespaces, applies the remappings of the launch file, and reports
endpoints that have no partner.

### CMake files

The analyzer reads `CMakeLists.txt` to find the source files of each executable and
library target. It also reads `ament_target_dependencies`, component registration and
`rosidl_generate_interfaces`.

## What the analyzer cannot see

The analyzer sees only what the source states. Each pattern it cannot see has a hazard
code, listed with its full message in
[Diagnostic Codes](../reference/diagnostic-codes.md) and with its fix in
[What to Change in Your Code](../guides/porting-guide.md). A warning is printed when
the analyzer runs, and generation goes on. An error
stops `colcon lf-generate` until you change the code or list the hazard code under
[`acknowledged_hazards`](../features/execution-config.md#acknowledged_hazards) in
`execution.yaml`.

| Pattern | Code |
|---------|------|
| A topic name built at run time (concatenation, a member, a parameter) | [RCLLF-H004](../reference/diagnostic-codes.md#rcllf-h004) (warning) |
| A timer created in an ordinary method or callback | [RCLLF-H006](../reference/diagnostic-codes.md#rcllf-h006) (warning) |
| A callback that is neither `std::bind(&Node::method, this)` nor an inline lambda | [RCLLF-H007](../reference/diagnostic-codes.md#rcllf-h007) (error) |
| A subscription, service, client or publisher created outside the constructor | [RCLLF-H013](../reference/diagnostic-codes.md#rcllf-h013) (error) |
| Work in `main()` outside callbacks, such as a `spin_some` loop that publishes | [RCLLF-H014](../reference/diagnostic-codes.md#rcllf-h014) (error) |
| Endpoints created in the constructor of a template base class that has more than plain type parameters | [RCLLF-H015](../reference/diagnostic-codes.md#rcllf-h015) (error) |
| One source file built into several executables with different compile definitions | [RCLLF-H016](../reference/diagnostic-codes.md#rcllf-h016) (error) |

## Next

- [The Generated Program](lf-generation.md) shows what `colcon lf-generate` makes
  from `system.json`.
- [Support Matrix](../features/support-matrix.md) lists which ROS 2 features convert.
- [Code Structure](../reference/code-structure.md#module-layout) lists the modules of
  the analyzer.
