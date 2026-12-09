# What to Change in Your Code

rcllf converts most ROS 2 node code as it is. Each ROS 2 construct has a few forms
that rcllf refuses or runs differently. For each such form you find the code rcllf
prints and the change to your code that removes it.

## Hazards and their codes { #hazards }

A *hazard* is a construct rcllf cannot run with its guarantees. Each kind of hazard
has a code of the form `RCLLF-Hnnn`, listed with its full message in
[Diagnostic Codes](../reference/diagnostic-codes.md). `colcon lf-analyze` finds the hazards, prints
them and stores them in `system.json` under `diagnostics`. `ros2 lf scan` lists them
without writing any file.

A hazard has one of three severities:

| Severity | What happens |
|---|---|
| error | `colcon lf-generate` refuses the system. |
| warning | The system generates. The message says what will behave differently. |
| info | The system generates. The message states a fact about the system. |

A refusal names the code, the node and the construct. This one comes from a node that
stores its timer callback in a local variable:

```text
  Error: generation refused — error-severity hazard diagnostics present:
    ! RCLLF-H007 (2 occurrence(s))
      node 'talker' creates timer 'timer_' (period 1000 ms) with callback argument `publish_message`, which is neither form the analyzer can model. ...
```

Most errors can be acknowledged. Listing the code under
[`acknowledged_hazards`](../reference/execution-yaml.md#acknowledged_hazards) in
`execution.yaml` lets generation go on:

```yaml
acknowledged_hazards:
  - RCLLF-H007
```

An acknowledgement skips the check and leaves the construct as it is. For several
codes the affected callback then never runs. The table row of a code states what an
acknowledgement leaves you with.

## Node classes and executables { #node-classes }

rcllf reads the C++ source and the `CMakeLists.txt` of each node the launch file
starts. The generated program replaces your `main()`: it constructs every node itself,
and the LF scheduler calls the callbacks in place of an executor.

| Your code | What rcllf does | Change |
|---|---|---|
| The node target is created inside a CMake function or macro of your own | Analysis fails: `the executable does not resolve to a source file in the package's CMakeLists.txt`. | Write `add_executable()`, or `add_library()` with `rclcpp_components_register_node()`, directly in `CMakeLists.txt`. |
| The node class has no constructor that takes `rclcpp::NodeOptions` | The program runs and warns `does not accept NodeOptions`. The node keeps the name and namespace from its constructor, so launch-file names and remappings do not reach it. | Add `const rclcpp::NodeOptions & options = rclcpp::NodeOptions()` to the constructor and pass it to `Node`. |
| `main()` does work outside callbacks, such as a `spin_some` loop that publishes | Error [RCLLF-H014](../reference/diagnostic-codes.md#rcllf-h014). That code never runs, because rcllf replaces `main()`. | Move the work into a timer callback. |
| One source file is built into several executables with different compile definitions | Error [RCLLF-H016](../reference/diagnostic-codes.md#rcllf-h016). rcllf cannot tell which variant belongs to the executable. | Declare the definition with `target_compile_definitions(<exe> PRIVATE NAME)` on that executable's target. |
| The node inherits its timers or subscriptions from a template base class that has more than plain type parameters | Error [RCLLF-H015](../reference/diagnostic-codes.md#rcllf-h015). A template base with type parameters only converts. | Give the template type parameters only and define its members in the class body, or create the endpoints in the node class itself. |
| The package was built without `compile_commands.json` | Analysis fails with `Unresolved include`, because the analyzer cannot find the headers the node includes. | Build with `--cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON`. |

## Timers { #timers }

A wall timer with a literal period converts as it is.
`create_wall_timer(1000ms, std::bind(&TimerNode::timer_callback, this))` in
the [timer tutorial](../tutorials/basics.md) becomes the LF timer
`timer t_timer_callback(1000 msec, 1000 msec)` and a reaction that calls your
`timer_callback`. The first tick comes one period after the start, as under stock
ROS 2.

| Your code | What rcllf does | Change |
|---|---|---|
| The period is computed from a parameter or another run-time value | The analyzer cannot read the period. `system.json` holds `period_ms: null`, and generation refuses with [RCLLF-R001](../reference/diagnostic-codes.md#rcllf-r001). This code cannot be acknowledged. | State the period in `execution.yaml`, as in [Timer period from a parameter](#timer-period-from-a-parameter). |
| The timer is created in an ordinary method or in a callback | Warning [RCLLF-H006](../reference/diagnostic-codes.md#rcllf-h006). The timer is left out of the program and its callback never runs. | Create the timer in the constructor or in a lifecycle hook. |
| The callback is first stored in a local variable and then passed | Error [RCLLF-H007](../reference/diagnostic-codes.md#rcllf-h007). With an acknowledgement the timer gets no reaction and never runs. | Pass `std::bind(&Class::method, this)` or an inline lambda as the whole argument. |

### Timer period from a parameter { #timer-period-from-a-parameter }

A node that reads its rate from a parameter creates its timer with a period the
source does not state:

```cpp
const double rate_hz = declare_parameter("rate_hz", 200.0);
timer_ = create_wall_timer(
  std::chrono::duration<double>(1.0 / rate_hz), std::bind(&MyNode::on_timer, this));
```

State the period the node will use in `execution.yaml`, with the
[`timers`](../reference/execution-yaml.md#timer-start-offsets-and-periods) key under the
node and the name of the timer's callback:

```yaml
nodes:
  my_node:
    timers:
      on_timer:
        period: "5 msec"
```

The value must equal the period the node creates the timer with at run time. At
startup rcllf finds the timer by its exact period and refuses to start if no timer of
the node has it. When you change the parameter, change this value too and regenerate.

## Publishers and subscriptions { #publishers-subscriptions }

A publisher and a subscription on one topic convert as they are, as in the
[publish and subscribe tutorial](../tutorials/basics.md). The subscription callback
becomes a reaction, and an LF connection from the publisher's reactor to the
subscriber's reactor fixes the order of the two callbacks. The message travels over
DDS as before.

The subscriber's callback receives exactly the message that a publish produced when
two conditions hold:

1. The publish is called from a timer or subscription callback.
2. rcllf can tell how many messages that callback publishes.

The topic connection is then an *admitted edge* of
[publication correspondence](../guarantees/delivery.md#when-it-applies). On a topic
whose publish breaks one of the two conditions, for example a publish from a thread the
node starts, the subscriber's callback takes the message that DDS has delivered by the
time it runs.

A connection has a logical delay of 0 unless you set one. With a delay of 5 ms the
subscriber's callback runs at the publisher's logical time plus 5 ms. You set the delay
with `colcon lf-generate --after-delay` or with the
[`after_delay` and `connections` keys](../reference/execution-yaml.md#the-after-delay-default)
of `execution.yaml`.

| Your code | What rcllf does | Change |
|---|---|---|
| The subscription callback is first stored in a local variable and then passed | Error [RCLLF-H007](../reference/diagnostic-codes.md#rcllf-h007). With an acknowledgement the subscription gets no reaction and its callback never runs. | Pass `std::bind(&Class::method, this, _1)` or an inline lambda as the whole argument. |
| A publisher or subscription is created in an ordinary method or in a callback | Error [RCLLF-H013](../reference/diagnostic-codes.md#rcllf-h013). With an acknowledgement the endpoint delivers nothing. | Create it in the constructor. |
| The topic name is built at run time from a member, a parameter or a concatenation | Warning [RCLLF-H004](../reference/diagnostic-codes.md#rcllf-h004). The connection may be missing from the program. | Use a string literal or a `constexpr` constant. |
| The node subscribes to a topic that no node of the system publishes | Generation refuses, because the callback would never run. The error prints the lines to add. | If the messages come from outside the system, list the topic under `external_topics`, see [Talk to Nodes Outside rcllf](external-topics.md). |
| The subscription uses `best_effort` reliability | Warning [RCLLF-H001](../reference/diagnostic-codes.md#rcllf-h001). DDS may drop a message. On an admitted edge the code is info, because the log then reports the missing message. | Use `reliable`, or accept the risk. |
| The subscription has queue depth 1 and its publisher is in the system | Warning [RCLLF-H002](../reference/diagnostic-codes.md#rcllf-h002). A burst of publishes keeps only the newest message. On an admitted edge rcllf keeps 8 messages in the reader. | Raise the depth if you need every message. |
| The QoS is an expression the analyzer cannot read | Info [RCLLF-H000](../reference/diagnostic-codes.md#rcllf-h000). The two QoS checks above cannot run at analysis and are repeated at startup. | Write the QoS as a literal or a named profile. |
| The node publishes in its constructor on a `transient_local` publisher with a depth above 1 | Error [RCLLF-H018](../reference/diagnostic-codes.md#rcllf-h018). With `KeepLast(1)` the message is delivered at the start tag to the `transient_local` subscriptions of the system. An edge between two federates does not replay it. | Give the publisher a depth of 1, or publish the first value from a timer. |
| The node relies on a DDS deadline, liveliness or lifespan event | These events follow the wall clock and never reach your callbacks. rcllf reports a [missing message](../guarantees/delivery.md) at a logical time by its own rule. | Register a `deadline_callback` on the subscription. rcllf calls it at a logical time for a missing message. |
| A launch file or the source turns on `use_intra_process_comms` | Error [RCLLF-H017](../reference/diagnostic-codes.md#rcllf-h017). | Remove the option. Nodes of one process exchange their messages through DDS. |

## Services { #services }

A client that calls `async_send_request` with a response callback converts as it is,
as in the [services tutorial](../tutorials/services-and-actions.md). The request, the
server's handler and the response callback become three reactions. With no delay set
they run in this order at one logical time.

| Your code | What rcllf does | Change |
|---|---|---|
| The client waits for the response inside a callback (`spin_until_future_complete`, `future.get()`, `future.wait_for()`, or a loop until a flag is set) | Error [RCLLF-H009](../reference/diagnostic-codes.md#rcllf-h009). The response is a later event, so the wait never sees it. With an acknowledgement every call times out. | Use `async_send_request` with a response callback. |
| A service handler or a response callback sends a request or an action goal | Error [RCLLF-H012](../reference/diagnostic-codes.md#rcllf-h012). With an acknowledgement the request is dropped at run time with a warning. | Send the request from a timer or subscription callback. |
| A service or client is created in an ordinary method or in a callback | Error [RCLLF-H013](../reference/diagnostic-codes.md#rcllf-h013). | Create it in the constructor. |
| A server outside the system serves the same service as a server inside it | The run is refused with [RCLLF-R004](../reference/diagnostic-codes.md#rcllf-r004). Clients outside the system are served. | Stop the other server or rename the service. |

## Actions { #actions }

An action server that advances its goals from callbacks converts, as in the
[actions tutorial](../tutorials/services-and-actions.md). Feedback and results then
reach the client at the same logical times in every run.

| Your code | What rcllf does | Change |
|---|---|---|
| The server sends feedback or the result from a thread it starts, such as an `execute()` thread started in `handle_accepted` | Error [RCLLF-H011](../reference/diagnostic-codes.md#rcllf-h011). With an acknowledgement the program generates and the thread's sends are refused at run time. | Queue the goal in `handle_accepted` and advance it from a timer callback. |
| A goal is sent from a service handler or a response callback | Error [RCLLF-H012](../reference/diagnostic-codes.md#rcllf-h012). | Send the goal from a timer or subscription callback. |
| The only clients of the server are outside the system | The server runs. Its goals arrive from outside, so the logical times of its callbacks follow the arrival and differ between runs. | Move the client into the launch file if the run must repeat. |
| The action has a client inside the system and one outside | The server takes no goal from the outside client. | Move the outside client into the launch file. |
| Several client nodes use one action | Generation is refused. | Use one client node per action. |
| One node has two actions where one name is a path suffix of the other, such as `move` and `/right/move` | Generation is refused. | Rename one action. |

## Lifecycle nodes { #lifecycle-nodes }

A managed lifecycle node converts, and the
[lifecycle tutorial](../tutorials/node-structure.md) runs one with transitions. A
lifecycle node usually creates its publishers in `on_configure` and its timers in
`on_activate`, so rcllf configures and activates the node at startup, before it looks
for the node's timers and subscriptions. It drives only the transitions that are
missing, so a node that is already active is left alone.

| Your code | What rcllf does | Change |
|---|---|---|
| `on_activate()` or `on_deactivate()` is overridden without a call to the base class | Warning [RCLLF-H005](../reference/diagnostic-codes.md#rcllf-h005). The publishers are never activated, so every publish is dropped. | End the hook with `return rclcpp_lifecycle::LifecycleNode::on_activate(state);`. |
| Another node or `ros2 lifecycle set` activates the node | rcllf has already activated the node at startup, because `auto_transition` is `true` by default. | Set [`auto_transition: false`](../reference/execution-yaml.md#lifecycle-auto-transition) for the node. Its callbacks do not run until it is active. |

When a transition takes effect:

- **Made by a reaction at tag T.** It holds for every reaction at a later tag, from
  the same tag in every run, so all reactions at T agree on the state. The node's
  entities are bound again after each change, and a handle the node drops at T stays
  valid for the other reactions at T. A `LifecyclePublisher` holds its activation for
  the tag as well, so a publish by another reaction at T does not depend on the
  reaction order.
- **Completed outside LF**, by `ros2 lifecycle set` or by a thread the node starts. It
  enters LF as a physical action and holds from the tag after that action. That tag
  follows the wall clock and differs between runs.
- **Without the lifecycle communication interface**, or in an executable without the
  binding's publication gate, rcllf reads the state when a callback returns or at a
  boundary. Such a transition carries no timestamp and can apply at a logical tag
  earlier than its physical time.

While a node is not active none of its callbacks run. A timer reaction is skipped, and
a message, request or response that its reaction takes is dropped.

A node that leaves the active state has the pending requests of its service clients
removed and the goals of its action clients cancelled at the first tag after the
deactivation, so a reactivated node starts with none. This holds for a client type the
analysis names in full (`pkg::srv::Name`, `pkg::action::Name`). A client of another
type keeps its work in flight, and the binding warns once.

## Components { #components }

A composable node converts like a node with its own executable, as in the
[components tutorial](../tutorials/node-structure.md). The analyzer reads its class in
the same way and records `RCLCPP_COMPONENTS_REGISTER_NODE` as the registration. The
generated program loads the component into its own process, next to the other nodes of
the launch file.

| Your code | What rcllf does | Change |
|---|---|---|
| The launch file sets `use_intra_process_comms` for a component | Error [RCLLF-H017](../reference/diagnostic-codes.md#rcllf-h017). | Remove the option. |
| A lifecycle node is registered with `rclcpp_components_register_nodes` | It is built as a non-component node, and generation says so by name. | |

## Callback groups { #callback-groups }

MutuallyExclusive and Reentrant callback groups convert, as the
[callback group tutorial](../tutorials/node-structure.md) shows. Callbacks of one
MutuallyExclusive group never run at the same time, as under stock ROS 2. Callbacks of
a Reentrant group may run at the same time as each other.

rcllf runs each callback at most once at a time. Under stock ROS 2 a Reentrant group
also lets one callback run twice at the same time, for two messages. Under rcllf the
callback handles the two messages one after the other, and generation prints a warning
for each callback of a Reentrant group.

## Parameters { #parameters }

Parameters convert as they are. A node declares and reads them as under stock ROS 2,
and the generated program loads the parameter files the launch file names, as in the
[parameter tutorial](../tutorials/basics.md). A timer period read from a parameter is
the one case that needs a change: its value goes into `execution.yaml`, as in
[Timer period from a parameter](#timer-period-from-a-parameter).

## Clocks and sleeping { #clocks }

Under rcllf the node's ROS clock returns logical time
([ADR 0001, LF Owns Time](https://github.com/CPS-RWTH/rcllf/blob/main/docs/internals/adr/0001-lf-owns-time.md)
records the decision and its reasons). `now()` returns the logical time of the running
callback, and that time stays fixed while the callback runs.
`std::chrono::steady_clock` and an `RCL_STEADY_TIME` clock return wall-clock time, as
before.

| Your code | What happens | Change |
|---|---|---|
| `now()` twice in one callback | Both calls return the same value. | |
| `now() - t_start` to measure how long the callback ran | The result is zero. | Measure with `steady_clock`. |
| `now()` in a constructor | No logical time exists yet. A warning, once per node, states the value returned: 0 for a component, the wall-clock time for other nodes. | Read the time in a callback. |
| `get_clock()->sleep_for()` or `sleep_until()` inside a callback | Logical time does not advance during a callback, so the sleep would never return. rcllf stops the program with a FATAL message that names the node and the callback. The analyzer reports the call as warning [RCLLF-H008](../reference/diagnostic-codes.md#rcllf-h008). | Use a timer for a delay, or a steady clock for a wall-clock wait. |
| The same sleep inside a callback of a component | The analyzer reports RCLLF-H008. The run does not detect it, and the callback hangs. | The same. |
| A sleep on the ROS clock in a constructor | The analyzer reports RCLLF-H008. The run allows the sleep. | |
| A sleep on a steady or system clock | Allowed. It blocks the callback for that wall-clock time. | |
| A sleep on the ROS clock in a thread the node starts | Allowed. The thread waits until logical time has advanced that far. | |
| A `rclcpp::Clock(RCL_ROS_TIME)` the node creates itself | It does not follow logical time. The first read in each callback logs an error that names the node and the callback. | Use the node's clock (`get_clock()`, `now()`). |
| A ROS-time clock the node creates and drives itself with a time override | It does not follow logical time, and its reads are not reported. | Use the node's clock. |
| A handler for forward time jumps on the node's clock | Refused when it is added, because logical time jumps forward at every step. Handlers for backward jumps and clock changes are allowed. On a component's clock, and on a clock that gets the handler before rcllf attaches it, the handler is not detected. | Remove the handler. |
| A timer created at run time from a computed timeout | The timer is not part of the program and never runs (RCLLF-H006). | Create every timer in the constructor. |

## Synchronizers and transforms { #synchronizers-and-transforms }

rcllf supports two-input `message_filters` synchronizers, and tf2 lookups through
`rcllf_tf2::AcquisitionLookup`. [Use Synchronizers and tf2](synchronizers-and-tf2.md)
has the rules for both, and the
[sensor fusion tutorial](../tutorials/sensor-fusion.md) runs two synchronizers.

| Your code | What rcllf does | Change |
|---|---|---|
| A two-input `message_filters` synchronizer with the `ExactTime` or `ApproximateTime` policy | Converts as it is when both inputs are published by nodes of the system. | |
| The same synchronizer with an input from outside the system | Error [RCLLF-H003](../reference/diagnostic-codes.md#rcllf-h003) with the reason `sync_input_legacy:external`. | Move the publisher into the launch file. |
| Any other `message_filters` form: three or more inputs, `LatestTime`, `Cache`, `TimeSequencer`, chained filters | Error RCLLF-H003. With an acknowledgement the program generates and rcllf makes no statement about what the filter delivers. | Rewrite the node to a two-input synchronizer. |
| A direct or blocking `tf2_ros::Buffer` lookup | Error [RCLLF-R002](../reference/diagnostic-codes.md#rcllf-r002). | Look transforms up through `rcllf_tf2::AcquisitionLookup`. |

## Launch files { #launch-files }

rcllf turns one launch file into one program, and
`ros2 lf launch <package> <launch stem>` starts it. The launch stem is the file name
without `.launch.py`, `.launch.xml` or `.launch.yaml`. Your original launch file keeps
starting the stock system. The
[multi-package tutorial](../tutorials/full-systems.md) converts a launch file with
namespaces, arguments, conditions and a parameter file.

The analyzer reads Python, XML and YAML launch files and follows what `ros2 launch`
would do:

- **Includes and groups.** Included launch files are followed. A `PushRosNamespace`
  inside a `GroupAction` prefixes the node and topic names of the group, for example
  `/robot_1/sensor_data`.
- **Launch arguments.** An argument takes its declared default. Pass another value
  with `colcon lf-analyze --launch-arg NAME:=VALUE`. The analysis is fixed to these
  values, so a different value needs a new analysis. An argument that a node's name,
  namespace, remapping or parameter uses and that has no value is an error.
- **Conditions.** `IfCondition` and `UnlessCondition` are evaluated with the argument
  values. A node whose condition is false is left out of the program. A condition the
  analyzer cannot evaluate keeps the node and prints a warning that the generated
  system assumes it starts.
- **Parameter files and remappings.** They are recorded and applied to the node in
  the generated program.

| Your launch file | What rcllf does | Change |
|---|---|---|
| It starts a node whose package source is not under `src/` of the workspace, such as a binary package from `/opt/ros` | Warning `not analyzed: package ... is not under .../src`. The node is left out of the program. | Add the package source to `src/` if the node belongs to the system. |
| Two launch files of one package have the same file name in different subdirectories | `colcon lf-analyze --package` refuses and names both, because they would share an output directory. | Rename one of them. |

## Next

- [Configure Execution](configure-execution.md) edits `execution.yaml` step by step:
  timer offsets, the number of threads and settings per subscription.
- [Support Matrix](../guarantees/support-matrix.md) lists every ROS 2 feature with its
  support state and the limits that apply.
