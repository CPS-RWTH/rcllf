# Run rcllf on Your Workspace

You convert a ROS 2 workspace of your own in five steps: mount it into the dev
container, build it, check it with `ros2 lf scan`, run `colcon lf` on one package and
start the generated program. A launch file then converts, converts with a warning, or
is refused, and each of the three results has its own next step.

You need the dev container from the [Quickstart](../getting-started/index.md). The
files each step writes and the terms used below are introduced in
[Your First LF Run](../getting-started/first-lf-run.md).

## What rcllf needs from your package

rcllf converts a package that meets the six requirements below. For a package that
breaks one, rcllf prints an error message or a hazard code such as `RCLLF-H007`, and
[What to Change in Your Code](porting-guide.md) gives the fix for each code.

- **C++ nodes (`rclcpp`)** that create their timers, publishers, subscriptions and
  services in the constructor. rcllf reads the source without running it, so it finds
  the setup that the constructor states.
- **A launch file** that starts the nodes. The analyzer reads it to find out which
  nodes run together, under which names, namespaces and remappings. Each launch file
  becomes one generated program.
- **Targets declared in `CMakeLists.txt` itself**: `add_executable()`, or
  `add_library()` with `rclcpp_components_register_node()` or
  `rclcpp_components_register_nodes()`. The analyzer reads these calls as written and
  does not expand CMake functions or macros of your own.
- **Callbacks written as the whole argument**: an inline lambda, or
  `std::bind(&Class::method, this)`.
- **A build with `compile_commands.json`** (`-DCMAKE_EXPORT_COMPILE_COMMANDS=ON`). The
  analyzer parses your sources with the flags the compiler used.
- **Node classes whose constructor takes `rclcpp::NodeOptions`** with a default value.
  The generated program creates one instance per launch-file node and passes the name
  and the remappings through `NodeOptions`.

## The example workspace

The example workspace is `~/my_ws`. It has three source trees under `src/`, all from
outside rcllf:

| Directory | What | Revision |
|---|---|---|
| `src/examples` | [ros2/examples](https://github.com/ros2/examples), branch `jazzy`, unmodified | `0700885` |
| `src/demos` | [ros2/demos](https://github.com/ros2/demos), branch `jazzy`, unmodified | `37e25e0` |
| `src/my_bringup` | a launch-only `ament_cmake` package written for this run | |

`my_bringup` holds `launch/minimal_pubsub.launch.py`, which starts the minimal publisher
and subscriber from ros2/examples:

```python
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package='examples_rclcpp_minimal_publisher',
             executable='publisher_member_function', name='minimal_publisher',
             output='screen'),
        Node(package='examples_rclcpp_minimal_subscriber',
             executable='subscriber_member_function', name='minimal_subscriber',
             output='screen'),
    ])
```

Its `CMakeLists.txt` installs `launch/`, and its `package.xml` lists the two example
packages as `exec_depend`.

## 1. Mount the workspace

From the rcllf checkout on the host:

```bash
docker compose run --rm -v ~/my_ws:/my_ws dev bash
```

The container runs as uid 1000, so that user needs write access to `~/my_ws`. rcllf
writes all its output into your workspace and leaves its own checkout unchanged.

## 2. Install dependencies and build

Inside the container:

```bash
source /workspace/packages/install/setup.bash
cd /my_ws
sudo apt-get update
rosdep update
rosdep install --from-paths src --ignore-src -y
colcon build --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON --packages-up-to my_bringup
source install/setup.bash
```

Both updates come first because the dev image ships without apt package lists and
without a rosdep cache. `--packages-up-to my_bringup` builds the bringup package and the packages it
depends on. Build every package whose nodes your launch file starts with
`-DCMAKE_EXPORT_COMPILE_COMMANDS=ON`, because the analyzer reads
`build/<package>/compile_commands.json`.

## 3. Check what converts

[`ros2 lf scan`](../reference/cli.md#ros2-lf-scan) reports for each launch file whether
it converts and which nodes and topics rcllf found. It writes no file.

```bash
ros2 lf scan --workspace /my_ws --package my_bringup
```

```
workspace /my_ws: 1 packages, 1 launch files yes=1, warn=0, no=0

my_bringup/minimal_pubsub.launch.py: convertible=yes, 2 nodes, 1 topics
  launched examples_rclcpp_minimal_publisher/publisher_member_function name=minimal_publisher namespace=None
  launched examples_rclcpp_minimal_subscriber/subscriber_member_function name=minimal_subscriber namespace=None
  node minimal_publisher (MinimalPublisher) pub ['/topic'] sub [] timers 1
  node minimal_subscriber (MinimalSubscriber) pub [] sub ['/topic'] timers 0
  topic /topic [std_msgs::msg::String] ['minimal_publisher'] -> ['minimal_subscriber']
```

`convertible` is `yes`, `warn` or `no`. For `warn` and `no` the scan prints the reason
below the line.

## 4. Run the pipeline

`colcon lf` runs the four steps Analyze, Configure, Generate and Build:

```bash
colcon lf --package my_bringup
source install/setup.bash
ros2 lf list
```

```
Step 1/4: colcon lf-analyze
==> Found 1 launch file(s) to analyze
--- my_bringup/minimal_pubsub.launch.py ---
  2 nodes, 1 topics, 0 services, 0 actions
  -> /my_ws/lf-analysis/my_bringup/minimal_pubsub/
...
Step 4/4: colcon lf-build
==> Building 1 generated package(s): lf_generated_my_bringup_minimalpubsub
...
==> All 1 generated package(s) built
Package                  Launch Stem                  Nodes  Type         Launch Ready
my_bringup               minimal_pubsub                   2  nodes        ready
```

`colcon lf --package` converts every launch file of the package. It ends with a table
that has one row per launch file and says whether the program was generated and
built, and it exits non-zero when a row failed.

`--package` takes the `<name>` from the package's `package.xml`, whatever its directory
is called. ros2/examples, for example, keeps `examples_rclcpp_minimal_publisher` in
`rclcpp/topics/minimal_publisher/`.

## 5. Start the generated program

```bash
ros2 lf launch my_bringup minimal_pubsub
```

```
[MinimalPubsub-1] [WARN] [ros2_lf_binding]: Node class 'MinimalPublisher' does not accept NodeOptions; instance identity not realized (instances share the constructor-defined node name and namespace).
[MinimalPubsub-1] [WARN] [ros2_lf_binding]: Node class 'MinimalSubscriber' does not accept NodeOptions; instance identity not realized (instances share the constructor-defined node name and namespace).
[MinimalPubsub-1] [INFO] [ros2_lf_binding.corr]: rcllf corr: admitted edge 0 MinimalPublisher -> MinimalSubscriber on '/topic' (d = 0 ns, ...)
[MinimalPubsub-1] [INFO] [ros2_lf_binding]: Bound subscription RID 1 (MinimalSubscriber::topic_callback, topic 'topic', resolved '/topic', take_mode=skip timeout_ms=100)
[MinimalPubsub-1] [INFO] [ros2_lf_binding]: Bound timer RID 0 (MinimalPublisher::timer_callback, period 500000000 ns)
[MinimalPubsub-1] [INFO] [minimal_publisher]: Publishing: 'Hello, world! 0'
[MinimalPubsub-1] [INFO] [minimal_subscriber]: I heard: 'Hello, world! 0'
[MinimalPubsub-1] [INFO] [minimal_publisher]: Publishing: 'Hello, world! 1'
[MinimalPubsub-1] [INFO] [minimal_subscriber]: I heard: 'Hello, world! 1'
...
[MinimalPubsub-1] [INFO] [ros2_lf_binding.corr]: rcllf corr: {"event":"reconcile", ... "outcomes":{"MATCHED":23}, ... "missing_total":0, ... "reconciled":true ...}
```

Read the log from the top:

- **The two `WARN` lines.** The ros2/examples node classes have a constructor without
  `rclcpp::NodeOptions`, so the launch file's `name=` and remappings cannot reach
  them. In this run the launch names equal the names in the constructors and nothing
  is remapped, so the run is the same as with `NodeOptions`.
- **The `admitted edge` line.** rcllf admitted `/topic` as an edge with
  [publication correspondence](../features/correspondence.md#when-it-applies): the
  subscriber's callback receives exactly the message that each publish produced.
  `d = 0 ns` is the logical delay of the connection, which is 0 because none is set. A
  topic that rcllf does not admit gets no such line, and its callback takes the
  message that DDS has delivered by the time the callback runs.
- **The `Bound` lines.** Each one names a callback that rcllf runs, with its reaction
  ID (`RID`), the number by which the generated program calls the callback. A callback
  without a `Bound` line never runs.
- **The node output.** Both nodes run in one process, `MinimalPubsub-1`. Each
  `Publishing` line is followed by the `I heard` line with the same value.
- **The `reconcile` line.** At the end of the run rcllf counts the messages of every
  admitted edge. In this run of 12 seconds all 23 messages were delivered
  (`"MATCHED":23`) and none was missing (`"missing_total":0`).

## Where the output goes

All output is written into the mounted workspace:

| Path under `/my_ws` | What |
|---|---|
| `lf-analysis/my_bringup/minimal_pubsub/system.json` | What the analyzer found: nodes, callbacks, topics, diagnostics |
| `lf-analysis/my_bringup/minimal_pubsub/nodes/`, `launch/` | One file per node, and the launch graph (`launch_graph.json`, `launch_graph.svg`) |
| `lf-analysis/my_bringup/minimal_pubsub/config/execution.yaml` | Your settings for this system. Created once and never overwritten |
| `lf-analysis/my_bringup/minimal_pubsub/lf/MinimalPubsub.lf` | The generated LF program |
| `lf-analysis/my_bringup/minimal_pubsub/resolved_model.json` | Every setting of the system after defaults and your `execution.yaml` were applied |
| `lf-generated/lf_generated_my_bringup_minimalpubsub/` | The generated colcon package |
| `lf-analysis/my_bringup/minimal_pubsub/viz/` | The [graphs of the system](../features/visualizations.md), among them `comm_graph.svg` with the nodes and topics. `colcon lf-analyze --package my_bringup` writes them when you run it on its own; `colcon lf` skips them |
| `build/`, `install/`, `log/` | colcon's usual output, now with the generated package |

## Converts, warns or is refused { #three-outcomes-and-what-to-do-next }

A launch file ends in one of three ways.

### It converts

`ros2 lf scan` prints `convertible=yes`, and the program builds and runs as in steps 3
to 5.

### It converts with a warning

The two `does not accept NodeOptions` lines of step 5 are such a warning. The generated
program prints them when it starts; `colcon lf-analyze` and `ros2 lf scan` do not. To
remove the warning, give the class a constructor that takes `NodeOptions`, as shown in
[Troubleshooting](../reference/troubleshooting.md#node-class-does-not-accept-nodeoptions).

A second kind of warning comes from the analyzer. A node whose package source is not
under `src/`, such as a binary package from `/opt/ros`, gives
`not analyzed: package ... is not under /my_ws/src`, and the generated program runs
without that node. Add its source to `src/` if it belongs to the system.

### It is refused

The talker and the listener of an unmodified ros2/demos `demo_nodes_cpp`, started from
a launch file in the same way, are refused at analysis:

```
  Error: node 'talker' (package 'demo_nodes_cpp', executable 'talker'): the executable does not resolve to a source file in the package's CMakeLists.txt
```

`ros2 lf scan` reports `convertible=no` with the same reason. `demo_nodes_cpp` creates
its targets inside its own CMake function, `create_demo_library()`, which the analyzer
does not expand. Write the `add_library` and
`rclcpp_components_register_node` calls for these nodes directly in `CMakeLists.txt`.
Analysis then passes and generation stops at the next problem:

```
  Error: generation refused — error-severity hazard diagnostics present:
    ! RCLLF-H007 (2 occurrence(s))
      node 'talker' creates timer 'timer_' (period 1000 ms) with callback argument `publish_message`, which is neither form the analyzer can model. ...
```

The demo stores each callback in a local variable before it passes it. Pass the
callback as an inline lambda or as `std::bind(&Class::method, this)`.

## Convert one launch file only

`colcon lf --package` converts every launch file of the package. To convert one launch
file, run the steps one by one and name the file in the first step:

```bash
colcon lf-analyze --package my_bringup --launch-file minimal_pubsub.launch.py
colcon lf-generate --system-json lf-analysis/my_bringup/minimal_pubsub/system.json
colcon lf-build --package my_bringup
```

The `--launch-file` option of
[`colcon lf-analyze`](../reference/cli.md#colcon-lf-analyze) takes the path relative to
`launch/`, or a bare file name that occurs once in the package. Launch files may sit in subdirectories of `launch/`, as in
ros2/demos, which keeps them in `launch/topics/` and `launch/services/`.
`colcon lf-generate --system-json <path>` generates exactly one system, and
`--package <name>` generates every analyzed system of a package.

## A package inside the rcllf checkout

A package can live in the rcllf checkout, next to the bundled examples.
`packages/` is the colcon workspace of the checkout and `packages/src/` holds its
packages. The container mounts the checkout, so a package you create there stays when
the container exits. With a package `my_robot` in `packages/src/` and a launch file
`launch/bringup.launch.py`:

```bash
cd /workspace/packages
colcon build --symlink-install --packages-select my_robot \
  --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
source install/setup.bash
colcon lf --package my_robot
source install/setup.bash
ros2 lf launch my_robot bringup
```

The package's `CMakeLists.txt` must install the launch directory
(`install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})`).
`packages/src/pubsub_example` is a two-node package of this shape to copy from.

## Where to look when a step fails

| Step | Where |
|---|---|
| Analyze | The `Error:` or `Warning:` line names the node, the package and the executable. [Troubleshooting](../reference/troubleshooting.md#colcon-lf-analyze-fails-with-error-node-for-a-launched-node) explains each message. |
| Configure, Generate | A refusal prints the hazard code (`RCLLF-H...`). [What to Change in Your Code](porting-guide.md) gives the fix. |
| Build | `log/latest_build/<generated package>/stdout_stderr.log` in your workspace. [Generated package names](../reference/cli.md#generated-package-names) gives the rule for the package name. |
| Run | The `Bound timer` and `Bound subscription` lines list every callback rcllf runs. A callback without such a line never runs. |

## Next

- [What to Change in Your Code](porting-guide.md), if a node was refused or you want to
  know the limits before you convert a larger system.
- [Configure Execution](configure-execution.md), if the system runs and you want to
  change timer offsets, the number of threads or the settings of one subscription.
