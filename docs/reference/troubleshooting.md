# Troubleshooting

Find the message or the symptom in the table and follow the link to its cause and its
fix. The sections follow the order of the work: container start, Analyze, Generate and
Build, Run, tracing.

## Find your symptom

| What you see | Section |
|---|---|
| `unprocessed future events` at Ctrl-C, `stderr output` after a build, `spline size > 1 not supported` | [Output that is not an error](#harmless-output) |
| The container stops at start with `reactor-c is empty` | [Container start](#third_partyreactor-c-is-empty-the-container-stops-at-start) |
| `Package '<name>' not found` | [Container start](#package-not-found) |
| Nodes of another container or machine show up | [Container start](#nodes-from-another-container-or-machine-show-up) |
| `colcon lf-analyze` fails: `Unresolved include`, `Error: node '...'`, `Could not load launch description`; `OpaqueFunction skipped` | [Analyze](#analyze) |
| `RCLLF-H0nn` or `RCLLF-R00n` in a message | [Generate and Build](#hazard-codes) |
| `colcon lf-generate` or the build stops: `arguments= entries`, `lfc runtime`, `lfc failed`, `undefined reference` | [Generate and Build](#lfc-path) |
| The program exits at start: `SYSTEM_JSON not set`, `Refusing to start` | [Run](#run) |
| RTI: `Port ... is not available`, every federate exits 1 | [Run](#rti-port-is-not-available-every-federate-exits-1) |
| The run ends with exit code 3 and `worker_lag_exceeded` | [Run](#worker-lag-exceeded) |
| A callback gets an old message or none | [Run](#a-subscriber-callback-sees-stale-data-or-none) |
| `Node::now()` or `steady_clock::now()` shows wall-clock time | [Run](#timer-fires-but-nodenow-returns-wall-time) |
| A timer never fires | [Run](#a-timer-never-fires) |
| An action server aborts at Ctrl-C: `goal that does not exist` | [Run](#action-server-aborts-on-ctrl-c-with-goal-that-does-not-exist) |
| DDS deadline events never fire | [Run](#dds-deadline-events-never-fire) |
| A saved log of `pubsub_example` or `fanin_order_example` to check | [Check a log with a script](#check-a-log-with-a-script) |
| A trace with only a few events, `rclcpp_executor_get_next_ready` events, or `colcon test` finds 0 tests | [Tracing and tests](#tracing) |
| A trace without `rcllf` events | [Tracing and tests](#no-rcllf-events) |

## Output that is not an error { #harmless-output }

### `WARNING: ---- There are 1 unprocessed future events` at Ctrl-C

```text
WARNING: ---- There are 1 unprocessed future events on the event queue.
WARNING: ---- The first future event has timestamp (5250000000, 0) after start tag.
WARNING: ---- Cleared 1 unprocessed events from the event queue.
---- Elapsed logical time (in nsec): 5,000,000,000
---- Elapsed physical time (in nsec): 5,192,066,107
```

**Cause:** When the program stops, the LF runtime reports the events that were still
scheduled. This is usually the next tick of a timer. It also reports how much logical
time and how much wall-clock time passed.

**Fix:** None is needed.

### `1 package had stderr output: lf_generated_...` after a build

**Cause:** The Lingua Franca compiler `lfc` prints its progress
(`Generating code for ...`, `Code generation finished.`) on stderr, and colcon reports
every package that printed on stderr. The first container start can report
`1 package had stderr output: ros2_lf_binding` in the same way. Those lines are
compiler warnings.

**Fix:** None is needed. The build succeeded when colcon prints `Finished <<<` for the
package and no package `failed`.

### `Warning: ... spline size > 1 not supported` during `colcon lf-analyze`

```text
Warning: n4_cb_state_callback -> n7_cb_fused_callback: spline size > 1 not supported
```

**Cause:** Graphviz prints this warning while it draws the system graph. It concerns
one arrow of the drawing.

**Fix:** None is needed. `system.json` and the generated program are not affected.

## Container start { #first-run }

### `third_party/reactor-c is empty` (the container stops at start)

```text
!!> third_party/reactor-c is empty: the repository was cloned without
!!> its reactor-c submodule, which the LF runtime is built from.
!!> Fix it on the host, in the repository root, then start again:
!!>     git submodule update --init third_party/reactor-c
```

**Cause:** The clone did not fetch the submodule with the LF runtime.

**Fix:** Run the printed command on the host, then start the container again.

### `Package '<name>' not found` { #package-not-found }

**Cause:** The package is not built. The container start builds the rcllf runtime and
a [default set of examples](docker.md#build-settings).

**Fix:** Name the package in `ENTRYPOINT_PACKAGES` and pass it with `-e`:

```bash
docker compose run --rm -e ENTRYPOINT_PACKAGES="action_example" dev
```

### Nodes from another container or machine show up

**Cause:** The dev container uses the network of the host and `ROS_DOMAIN_ID=0`
unless you set another value on the host. ROS 2 systems on the same network and domain
see each other's topics.

**Fix:** Pick a domain of your own:

```bash
ROS_DOMAIN_ID=37 docker compose run --rm dev
```

## Analyze

### `colcon lf-analyze` fails with `Unresolved include` or a libclang error

```text
  Unresolved include: node 'aeb_sim' (source .../src/aeb_mujoco_sim_node.cpp): 'mujoco/mujoco.h' not found, included from .../aeb_mujoco_sim_node.hpp:18
  Error: node 'aeb_sim' (source .../src/aeb_mujoco_sim_node.cpp) has unresolved include(s) 'mujoco/mujoco.h', so timers, publishers or subscriptions can be missing from the analysis. Make the headers reachable (build the package with -DCMAKE_EXPORT_COMPILE_COMMANDS=ON, or install them under install/<pkg>/include) and re-run colcon lf-analyze.
```

**Cause:** The analyzer parses each node with libclang. When libclang cannot find a
header, it stops reading templates, and `create_publisher`, `create_subscription` and
`create_wall_timer` calls can drop out of the result. The analyzer therefore fails on
every unresolved include in a node source. When the missing header holds the node
class itself, the error reads `no ROS2 node class found, because of unresolved
include(s)` and names the header.

Every other libclang error fails in the same way, for example an unknown type from a
missing `-D` flag:

```text
  Error: node 'my_node' (source .../src/my_node.cpp): libclang reported error(s) 'unknown type name 'vendor_t'', so timers, publishers or subscriptions can be missing from the analysis. ...
```

**Fix:** Build the package with `-DCMAKE_EXPORT_COMPILE_COMMANDS=ON`, or set the
option in its `CMakeLists.txt`. The analyzer then uses the real compiler flags, with
the `-D` definitions of the package. Without `compile_commands.json` the analyzer
searches these folders, in this order:

1. the package's own `include/`,
2. every `install/*/include`,
3. `/opt/ros/<distro>/include`,
4. `build/<pkg>/include` and `build/<pkg>/*/include`, where a build unpacks a vendored
   SDK.

A header outside these folders needs the compile commands, or an
`install(DIRECTORY ...)` into the include folder of the package.

### `colcon lf-analyze` fails with `Error: node '...'` for a launched node { #colcon-lf-analyze-fails-with-error-node-for-a-launched-node }

```text
  Error: node 'ghost' (package 'my_pkg', executable 'not_a_target'): the executable does not resolve to a source file in the package's CMakeLists.txt
```

**Cause:** Every node that a launch file starts from a C++ package under `src/` must
become a node in `system.json`. The analyzer stops in these cases:

- The executable is not an `add_executable` target in the `CMakeLists.txt` of the
  package.
- The target is created inside a CMake function or macro of the package. The analyzer
  reads the `add_executable`, `add_library` and `rclcpp_components_register_node(s)`
  calls written in `CMakeLists.txt` and does not expand functions or macros.
- The source file is missing.
- The source holds no ROS 2 node class.
- The `package.xml` declares the build type `ament_cmake` or `cmake`, and the package
  has no `CMakeLists.txt`.

**Fix:** Correct the executable name in the launch file or the target in
`CMakeLists.txt`. For a target built by a CMake function, write the `add_library` and
`rclcpp_components_register_node` calls for that node directly in `CMakeLists.txt`.
The analyzer has no option that leaves such a node out.

The analyzer reports a node from a package it does not analyze with a warning and goes
on:

```text
  Warning: node 'rviz2' (package 'rviz2', executable 'rviz2') not analyzed: package 'rviz2' is not under .../src
  Warning: node 'py_node' (package 'py_pkg', executable 'py_node') not analyzed: package 'py_pkg' has build type 'ament_python', so it is not a C++ package
```

Such a node is not in `system.json`. This is the case for a binary package from
`/opt/ros` and for a package that is not a C++ package. To get the node of a binary
package into the system, add the package source to `src/`.

### `Could not load launch description ...; no nodes were analyzed`

```text
  Error: /workspace/packages/src/action_example/launch/bringup.launch.py: Could not load launch description from /workspace/packages/src/action_example/launch/bringup.launch.py; no nodes were analyzed
  Hint: a launch file that finds a package with get_package_share_directory or FindPackageShare loads only after that package is built and sourced. Build it first (colcon build --packages-up-to action_example, then source install/setup.bash; in Docker: docker compose run --rm -e ENTRYPOINT_PACKAGES="action_example" ...) and re-run colcon lf-analyze
```

**Cause:** The launch file looks up the install folder of a package that is not built.
Here `bringup.launch.py` includes two launch files of its own package.

**Fix:** Build the package first, as the hint says. In the dev container, start it
with `-e ENTRYPOINT_PACKAGES="<package>"`.

### `OpaqueFunction skipped: launch configuration '...' does not exist`

```text
OpaqueFunction skipped: launch configuration 'sensor_model' does not exist
```

**Cause:** The launch file is a building block. A parent launch file includes it and
sets the configuration with `launch_arguments=`. Analyzed on its own, the file lacks
that value.

**Fix:** Analyze the top-level launch file, the one that includes this file with its
arguments.

## Generate and Build { #lfc-path }

### Generation refused with `RCLLF-...` { #hazard-codes }

**Cause:** rcllf found a construct that it cannot run with its guarantees. The Analyze
step prints each one with a code, the node and the reason. A code of the level `error`
stops the Generate step.

**Fix:** Look up the code in [Diagnostic Codes](diagnostic-codes.md). Its entry gives
the meaning, the fix and whether the code can be listed under `acknowledged_hazards`
in `execution.yaml`. [What to Change in Your Code](../guides/porting-guide.md) shows
the code changes for the common cases.

### `colcon lf-generate` fails with `the lfc runtime cannot apply these arguments= entries`

**Cause:** The generated program creates every node itself from
`rclcpp::NodeOptions` and never runs the node's own `main()`. From
`Node(arguments=[...])` or `ros_arguments=` in a launch file it applies the remap rules
(`-r`, `--remap`, including `__node`, `__name` and `__ns`) and the parameter rules
(`-p`, `--param`), in the order in which `ros2 launch` passes them. rcllf refuses every
other entry: plain arguments for `main()`, `--params-file`, process-wide flags such as
`--log-level` or `--enclave`, a relative `__ns`, and a topic remap for one node
(`node:topic:=x`).

**Fix:** Move the setting into a field of the launch file that rcllf applies: a
parameter file into `parameters=[...]`, a remap into `remappings=`, a name or namespace
into `name=` and `namespace=`.

### `lfc runtime ... is not the patched runtime`

**Cause:** The image is older than the source tree. rcllf patches the LF runtime
inside the image, and the checkout has a patch that the image lacks. The
[check for the patched LF runtime](docker.md#the-check-for-the-patched-lf-runtime)
refuses such an image.

**Fix:** `docker compose run` uses the local image as it is and never builds it again,
so build the image yourself with `docker compose build dev`. Or pull the release image
`ghcr.io/cps-rwth/rcllf:<version>-deps` and
[tag it](docker.md#pulling-pre-built-images) as `ghcr.io/cps-rwth/rcllf:dev`.

### `lfc failed with exit code No such file or directory`

```text
CMake Error at CMakeLists.txt:<line> (message):
  lfc failed with exit code No such file or directory
```

**Cause:** The build cannot find `lfc`. This happens outside the dev container. The
image holds `lfc` at `/opt/lfc/bin/lfc`.

**Fix:** Build inside the dev container, or with the `lf-build` service:

```bash
docker compose --profile lf run --rm lf-build             # pubsub_example (the default)
```

### `undefined reference to _lf_get_environments`

**Cause:** A test binary or the binding library is linked without the symbol that
`lfc` generates into the final program.

**Fix:** Link the symbol as
[Binding Internals](ros2-lf-binding.md#lf-get-environments) shows for the library, for
a test binary and for an application.

## Run

### `SYSTEM_JSON not set` (process exits immediately) { #system_json-not-set-process-exits-immediately }

```text
[FATAL] [lf_component_manager]: SYSTEM_JSON not set and --system-json not provided. The lfc runtime cannot load any components without a system.json path. Pass it via the SYSTEM_JSON env var or --system-json <path>.
```

**Cause:** The generated program reads `system.json` to know which nodes to create. A
generated launch file sets `SYSTEM_JSON`. The error appears when you start the
executable by hand or from a launch file of your own.

**Fix:** Pass the path in the environment variable or as an argument:

```bash
SYSTEM_JSON=/workspace/path/to/system.json ./<binary>
./<binary> --system-json /workspace/path/to/system.json
```

No Compose service sets the variable. For a run by hand through Compose, pass it with
`-e`:

```bash
docker compose run --rm -e SYSTEM_JSON=/workspace/packages/lf-analysis/<package>/<system>/system.json dev ./<binary>
```

### `ros2_lf_bind_node: ... Refusing to start.`

```text
[FATAL] [ros2_lf_binding]: ros2_lf_bind_node: <reason>. Refusing to start.
```

**Cause:** At start the binding matches every timer, subscription, service and action
of a node to a reaction ID from `system.json`. It stops the program when one of them
does not fit. The `<reason>` names it and the node.

**Fix:** by reason:

- **`... has no reaction ID. The analyzer did not extract it ...`** The node created
  something the analyzer did not see. The usual cases are one callback shared by two
  timers or subscriptions, and a timer or subscription created outside the
  constructor. Give each its own callback, create it in the constructor, and run
  `colcon lf-analyze` again.
- **`... bound twice: to ... and to ...`** Two reaction IDs fit the same timer or
  subscription. Run `colcon lf-analyze` again, so that `system.json` matches the
  current source.
- **`... has no reaction ID and sits in ... outside the LF schedule`** A library
  thread owns the subscription, for example a `tf2_ros::TransformListener` with an
  executor of its own. Create it without its own executor.
  [tf2 Lookups](../features/tf2.md) shows the supported form.
  [RCLLF-R002](diagnostic-codes.md#rcllf-r002) can be acknowledged in `execution.yaml`
  to run the system as unsupported.

### Node class does not accept NodeOptions { #node-class-does-not-accept-nodeoptions }

```text
[WARN] [ros2_lf_binding]: Node class 'MyNode' does not accept NodeOptions; instance identity not realized
(instances share the constructor-defined node name and namespace). Add a
`const rclcpp::NodeOptions &` constructor parameter to fix.
```

**Cause:** The generated program creates each node of the launch file itself and
passes the node name, the namespace and the remappings through `rclcpp::NodeOptions`.
A class whose constructor takes no `NodeOptions` keeps the name and namespace from its
constructor. Two instances of the class then collide, and a rename in the launch file
is lost.

**Fix:** Give the constructor a `NodeOptions` parameter with a default:

```cpp
explicit MyNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
: Node("my_node", options) { ... }
```

### RTI: `Port ... is not available`, every federate exits 1

With `RTI_PORT=15135` held by another process:

```text
[RTI-1] FATAL ERROR: Failed to bind the socket. Port 15135 is not available.
[ERROR] [launch]: Caught exception in launch (see debug for traceback): rcllf: the RTI exited 1, the run failed
[federate__gg_sub-4] [ERROR] [1796197135.546260484] [ros2_lf_binding]: rcllf: SIGINT during startup (initializing rclcpp), before connecting to the RTI at localhost:15135; exiting with code 1
[ERROR] [launch]: Caught exception in launch (see debug for traceback): rcllf: federate gg_sub exited 1, the run failed
```

**Cause:** Another process holds the RTI port. Often it is the RTI of an earlier run
that is still alive. The RTI exits, and launch stops the federates before they
connect.

**Fix:** Find the process on the port and end it, or give this run another port:

```bash
ss -ltnp 'sport = :15135'
RTI_PORT=15136 ros2 launch lf_generated_fanin_order_example_gg_federated lf_gg_federated.launch.py
```

### The run ends with exit code 3 and `worker_lag_exceeded` { #worker-lag-exceeded }

**Cause:** A program with admitted edges checks that it keeps up with the wall clock.
When it falls further behind than its bound, it logs `worker_lag_exceeded` and ends
with exit code 3. The bound is
[`max_worker_lag_ms`](../features/execution-config.md#correspondence-bounds) in
`execution.yaml`. When it is not set, it is twice the longest time an admitted edge
waits for a message. For `brake_fusion` the bound is 200 ms. The usual reason is a
loaded machine or a machine with few cores. Discard the output of such a run.

**Fix:**

- Close other work on the machine and run again.
- Run on a machine with more cores. On a machine with 2 virtual CPUs `brake_fusion`
  sometimes falls behind, at times in several runs in a row.
- Check the number of LF worker threads. `brake_fusion` fixes it at two with the
  launch argument `rcllf_workers`. Without this, a host with many cores runs eight
  worker threads. On an idle 24-core host, 2 of 10 runs with eight worker threads fell
  behind, and 10 of 10 runs with two finished. To try another count for one run, put
  `RCLLF_LF_ARGS="-w N"` in front of the launch command.

### Action server aborts on Ctrl-C with `goal that does not exist`

```text
terminate called after throwing an instance of 'std::runtime_error'
  what():  Asked to publish result for goal that does not exist
```

**Cause:** A goal was still active when the program shut down. A goal handle that is
destroyed while it is active publishes a result, and this throws after the shutdown.
Stock ROS 2 shows the same abort. `Failed to publish feedback: feedback publisher is
invalid` and `context cannot be slept with because it's invalid` have the same cause.

**Fix:** Abort every active goal in a pre-shutdown callback.
[Actions](../examples/action-example.md#shutdown-during-a-goal) shows the code.

### A subscriber callback sees stale data, or none { #a-subscriber-callback-sees-stale-data-or-none }

**Symptom:** A subscriber's callback runs with an older message than the one the
publisher published last, or it does not run for a publish.

**Cause:** The edge from the publisher to this subscriber is not admitted, so rcllf
does not pair the publish with a delivery. The callback takes the message that DDS has
delivered by the time the callback runs. The log at start and
`correspondence.json` in the generated package list these topics with the reason.

**Fix:** [Missing Messages](../features/missing-messages.md#stale-or-no-message) has
the causes in detail and the settings that help.

### Timer fires but `Node::now()` returns wall time { #timer-fires-but-nodenow-returns-wall-time }

**Cause:** rcllf sets the node clock of every node it creates to logical time. These
clocks keep wall-clock time:

- an `rclcpp::Clock` that the node creates itself,
- the clock of a node created outside the generated program,
- the steady and the system clocks.

`ros2_lf_binding` logs one of two messages when a node clock stays on wall-clock time:

- `Node '<name>' has no TimeSource /clock subscription; its now() stays on physical
  time instead of LF logical time`. The node has no time source that rcllf can feed.
- `Node '<name>': setting use_sim_time=false was rejected: ...`. The parameters of the
  node set `use_sim_time=true`, and rcllf could not take the node off `/clock`.

**Fix:** Read the time with `this->now()` or `this->get_clock()`. Do not set
`use_sim_time` on a node that runs under rcllf.
[What to Change in Your Code](../guides/porting-guide.md#clocks) lists every clock and
what it returns under rcllf.

### `steady_clock::now()` returns wall time { #steady_clocknow-returns-wall-time }

**Cause:** rcllf leaves `RCL_STEADY_TIME` and `std::chrono::steady_clock` unchanged,
so they return wall-clock time.

**Fix:** Use them for measurements and logging only. A callback that decides
something by the time must read the node clock.
[What to Change in Your Code](../guides/porting-guide.md#clocks) has the table of the
clocks.

### A timer never fires { #a-timer-never-fires }

**Cause:** One of two:

- The node created the timer after the program started, for example inside a
  callback. rcllf binds the timers that exist when the program starts. The Analyze
  step reports such a timer as [RCLLF-H006](diagnostic-codes.md#rcllf-h006).
- The code called `cancel()` on the timer. A bound timer skips its callback after
  `cancel()` until `reset()`, as under stock ROS 2.

**Fix:** Create every timer in the constructor. Call `reset()` to start a canceled
timer again.

### DDS deadline events never fire

**Cause:** DDS deadline, liveliness and lifespan events follow the wall clock. rcllf
keeps them from your callbacks and reports a missing message at a logical time
instead.

**Fix:** Register a `deadline_callback` on the subscription. rcllf calls it at a
logical time for a missing message and for a publisher that falls silent.
[Missing Messages](../features/missing-messages.md) describes it.

## Check a log with a script

Two scripts check a saved log of an example run. Run them from the checkout:

```bash
python3 scripts/check_tutorial_output.py <log>   # pubsub_example
python3 scripts/check_fanin_output.py <log>      # fanin_order_example
```

- `check_tutorial_output.py` checks that every publish is heard once, with the same
  values and in order. It prints one summary line such as
  `published 39 (k=0..38), heard 39, values 20+k/40+k/1013+k, alternating`.
- `check_fanin_output.py` checks the order of the messages of the two publishers in
  the Quickstart's step 4.

Both exit with 0 on success. On a failure they print a `mismatch:` line and exit
with 1.

## Tracing and tests { #tracing }

### A trace has only a few `callback_start` events

**Cause:** The traced program created no nodes, for example after
[`SYSTEM_JSON not set`](#system_json-not-set-process-exits-immediately).

**Fix:** Read the log of the run for errors at start.

### A trace holds `ros2` events but no `rcllf` events { #no-rcllf-events }

**Cause:** The program ran in a container started with a plain `docker run`. Docker's
default shared memory is too small for the `rcllf` trace channel, and the tracer
reports no error.

**Fix:** Start the container with `--shm-size 1g` or `--ipc host`, as
[Record a trace](../features/tracing.md#recording-a-trace) says. The Compose services
need no change.

### `rclcpp_executor_get_next_ready` events in a trace of a generated program

**Cause:** The component manager of the generated program is a node itself and sits in
a `SingleThreadedExecutor`. This executor runs no callback of your nodes, and it still
writes its trace events.

**Fix:** None is needed. The trace tools assign callbacks to nodes by the
`rclcpp_callback_register` events.

### `colcon test` reports 0 tests

**Cause:** The normal build does not build the tests of `ros2_lf_binding`.

**Fix:** [Binding Internals](ros2-lf-binding.md#colcon-test-reports-0-tests) has the
command.

## Known limits { #known-limitations }

The [Support Matrix](../features/support-matrix.md) lists every ROS 2 feature with
its support state and its limits.
