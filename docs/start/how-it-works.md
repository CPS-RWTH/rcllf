# How rcllf Works

<!-- doccheck page cwd=/workspace -->

rcllf replaces the ROS 2 executor with a program generated in Lingua Franca (LF). The
program holds all nodes that one launch file starts, gives every timer tick and every
message a logical time, and calls your callbacks in the order of their logical times.
Your node classes and callbacks stay as they are.

## Why replace the executor

The rclcpp
[single-threaded executor](https://docs.ros.org/en/jazzy/Concepts/Intermediate/About-Executors.html)
works in rounds. In each round it first collects the timers and subscriptions that are
ready. It then runs all ready timers and one message per ready subscription, and
starts the next round. Which timers and subscriptions are ready at the start of a round
depends on DDS delivery, on OS scheduling and on the phase of the timers. Two runs with
the same inputs can therefore run the callbacks in a different order, and a callback
can see different data.

Executor tuning with priorities, callback groups or chain-aware scheduling bounds
when callbacks run. It does not fix the order of callbacks across nodes, or what each
callback sees. ROS 2 has no clock that orders the events of two nodes against each
other, so their callbacks can interleave differently in every run.

rcllf gives every node of a system the same logical time, and the generated program
fixes the order of callbacks:

- Callbacks run in the order of their logical times.
- At one logical time, a callback that receives a message runs after the callback
  that published it.
- Two callbacks of one node that are due at the same logical time run in the order
  the generated program declares them.
- Callbacks of two nodes that exchange no messages stay unordered against each other,
  so they can run at the same time on different threads.

Thread scheduling and DDS delivery leave this order unchanged.

## Two publishers, one subscriber { #two-publishers-one-subscriber }

`fanin_order_example` starts three nodes. `gg_pub_a` and `gg_pub_b` are two instances
of one publisher class; each publishes on `/cmd` every 20 ms. `gg_sub` subscribes to
`/cmd` and logs every delivery as a `gg_rx` line with the publisher (`pub`) and its
sequence number (`seq`).

Each of the three runs prints `gg_rx` lines. Compare the order of `a` and `b`. Stop
each run with Ctrl-C. The commands run in the
[dev container](quickstart.md#1-start-the-container), from the colcon workspace. In a
new shell, go there first:

<!-- doccheck run -->

```bash
cd packages && source install/setup.bash
```

### Stock ROS 2

<!-- doccheck run stop=3 -->

```bash
ros2 launch fanin_order_example gg.launch.py
```

<!-- doccheck expect mask=fanin-order -->

```text
[gg_subscriber-3] [INFO] [1796046295.105885993] [gg_sub]: gg_rx {"i":0,"pub":"b","seq":0,"steady_ns":924580543878596}
[gg_subscriber-3] [INFO] [1796046295.106169163] [gg_sub]: gg_rx {"i":1,"pub":"a","seq":0,"steady_ns":924580544166466}
[gg_subscriber-3] [INFO] [1796046295.125879627] [gg_sub]: gg_rx {"i":2,"pub":"b","seq":1,"steady_ns":924580563872900}
[gg_subscriber-3] [INFO] [1796046295.126186457] [gg_sub]: gg_rx {"i":3,"pub":"a","seq":1,"steady_ns":924580564183680}
```

The three nodes are three processes. `gg_sub` gets the messages in the order in which
they arrive, and that order depends on when each publisher process started and on
scheduling. This run delivered `b` before `a`. Another run can deliver `a` before `b`,
and the order can change within a run.

### rcllf, one process

<!-- doccheck run stop=3 -->

```bash
colcon lf --package fanin_order_example && source install/setup.bash
ros2 launch lf_generated_fanin_order_example_gg lf_gg.launch.py
```

<!-- doccheck expect -->

```text
[Gg-1] [INFO] [1796046734.285604276] [gg_sub]: gg_rx {"i":0,"pub":"a","seq":0,"steady_ns":925019723601479}
[Gg-1] [INFO] [1796046734.285706846] [gg_sub]: gg_rx {"i":1,"pub":"b","seq":0,"steady_ns":925019723704599}
[Gg-1] [INFO] [1796046734.305493755] [gg_sub]: gg_rx {"i":2,"pub":"a","seq":1,"steady_ns":925019743491218}
[Gg-1] [INFO] [1796046734.305557345] [gg_sub]: gg_rx {"i":3,"pub":"b","seq":1,"steady_ns":925019743555178}
```

An *edge* is one publisher-to-subscriber connection on a topic. On an *admitted edge*,
rcllf delivers to the subscriber exactly the message that each publish produced, and
the log reports a message that does not arrive in time. rcllf calls this
[publication correspondence](../guarantees/delivery.md). An edge is admitted when the
publish comes from a timer or subscription callback and rcllf knows a bound on how many
messages that callback publishes.

The two edges into `gg_sub` are admitted. Several admitted edges into one subscription
form a *fan-in group*, and rcllf delivers their messages in
[one fixed order](../guarantees/delivery.md#several-publishers-into-one-subscription).
Messages are sorted by logical time. Two messages with the same logical time are sorted
by the *rank* of their publisher, which is its alphabetical position. `gg_pub_a` comes
before `gg_pub_b`, so every run delivers `a` before `b`.

### rcllf, one process per node

A system can also run as several processes. Each process is then one LF program,
called a *federate*. `--federate per-node` generates one federate per node;
[other groupings](../guides/federation.md#choose-how-nodes-are-grouped) put several
nodes into one federate. The generated launch file starts the three federates and the
*RTI*, the LF process that coordinates logical time between them.

The three commands below are the Analyze, Generate and Build steps of `colcon lf`, run
one at a time. `--federate` is an option of the Generate step.

<!-- doccheck run stop=6 -->

```bash
colcon lf-analyze --package fanin_order_example --launch-file gg.launch.py
colcon lf-generate --package fanin_order_example --federate per-node
colcon lf-build --package fanin_order_example && source install/setup.bash
ros2 launch lf_generated_fanin_order_example_gg_federated lf_gg_federated.launch.py
```

<!-- doccheck expect -->

```text
[federate__gg_sub-4] [INFO] [1796046794.881708597] [gg_sub]: gg_rx {"i":0,"pub":"a","seq":0,"steady_ns":925080319705670}
[federate__gg_sub-4] [INFO] [1796046794.881916467] [gg_sub]: gg_rx {"i":1,"pub":"b","seq":0,"steady_ns":925080319914070}
[federate__gg_sub-4] [INFO] [1796046794.901136705] [gg_sub]: gg_rx {"i":2,"pub":"a","seq":1,"steady_ns":925080339134298}
[federate__gg_sub-4] [INFO] [1796046794.901199235] [gg_sub]: gg_rx {"i":3,"pub":"b","seq":1,"steady_ns":925080339197128}
```

The process layout is that of the stock ROS 2 run: one process per node, with the
messages sent over DDS. The delivery order is that of the run in one process
under rcllf, because the ranks are fixed before the program is split.

## When rcllf fits

- A bug shows up on one machine and not on another, and the cause is the order in
  which callbacks ran. rcllf removes that source of variation.
- Two runs with the same inputs must give the same outputs, for testing or for
  certification evidence.
- The nodes are written in C++ with rclcpp, a Python launch file starts them, and they
  create their timers, subscriptions and clients in the constructor or in a lifecycle
  hook. They use the ROS 2 features that the
  [Support Matrix](../guarantees/support-matrix.md) lists as supported.

It does not fit in these cases:

- The system must become faster, or needs hard bounds on response times. rcllf does
  not make callbacks faster and gives no bound in wall-clock time.
- The inputs come from outside the system, and the time at which they arrive carries
  the information. Such inputs get the logical time of their arrival, which differs
  between runs, so they fall outside
  [what rcllf guarantees](../guarantees/index.md#the-determinism-claim).
- The nodes are written in Python. rcllf converts C++ nodes only.
- The code relies on one of the [patterns rcllf refuses](#what-rcllf-refuses) and
  cannot be changed.

## What it costs { #the-tradeoff-a-declared-delay }

Every connection between two nodes has a declared logical delay d. The default is 0.
You set another value with `--after-delay` or in `execution.yaml`. A message published
at logical time `T` reaches the subscriber's callback at logical time `T + d`, however
long DDS took to deliver it.

rcllf holds the program to the declared delay: the subscriber runs its callback for
`T + d` only after the message published at `T` has arrived. A slow delivery therefore
holds the callback back in wall-clock time, and the callback still sees the same
message. rcllf trades response time for a repeatable mapping from inputs to outputs.

rcllf leaves the wall-clock timing of callbacks to the operating system's scheduler. A
system that needs bounds on response times needs a real-time scheduler in addition to
rcllf.

## The steps

[`colcon lf --package <package>`](../reference/cli.md) runs the first four steps on
every launch file of the package, without manual work. `ros2 lf launch` then runs the
result. You never write LF code. The generated program is readable under
`lf-analysis/<package>/<launch>/lf/*.lf`, and
[Your First LF Run](../tutorials/first-run.md#4-generate) explains one such file part by
part.

| Step | Command | Reads | Writes |
|---|---|---|---|
| [Analyze](../tutorials/first-run.md#2-analyze) | `colcon lf-analyze` | the launch files and the C++ node sources, without running them | `system.json`: the nodes, their callbacks, and the topics, services and actions between them |
| [Configure](../tutorials/first-run.md#3-configure) | `colcon lf-configure` | `system.json` | `config/execution.yaml`, the settings file you edit, and `config/execution.reference.yaml` |
| [Generate](../tutorials/first-run.md#4-generate) | `colcon lf-generate` | `system.json` and `execution.yaml` | the LF program, and a colcon package that builds it |
| [Build](../tutorials/first-run.md#5-build) | `colcon lf-build` | the generated package and your node sources | one executable and a launch file for it |
| [Run](../tutorials/first-run.md#6-run) | `ros2 lf launch <package> <launch stem>` | the executable and the launch file of a built system; `ros2 lf list` prints the built systems | the log of the run |

`colcon lf-configure` writes two files into `config/` next to `system.json`:

- [`config/execution.yaml`](../reference/execution-yaml.md) is the file you edit to
  [change a setting](../guides/configure-execution.md): delays, worker threads, timer
  offsets and per-subscription settings. As written it sets nothing, so the program
  runs with the default settings.
- `config/execution.reference.yaml` lists every setting you can put into
  `execution.yaml`, with its default.

## What the analyzer reads { #what-the-analyzer-reads }

[`colcon lf-analyze`](../reference/cli.md#colcon-lf-analyze) reads a ROS 2 package
without running it and writes one `system.json` per launch file. Every later step reads
this file.

**Launch files.** The analyzer reads Python, XML and YAML launch files through the
ROS 2 launch library, which gives the same launch description for all three formats.
It records:

- Node declarations with package, executable, namespace and parameters.
- Included launch files, resolved recursively.
- Launch arguments with their defaults and choices.
- Group actions with `PushRosNamespace`, and the conditions `IfCondition` and
  `UnlessCondition`.
- Remappings and references to parameter files.
- Containers for composable nodes with the components they load.

**Node sources.** The analyzer parses the C++ source with libclang, using the
`compile_commands.json` of the package. From each node class it records:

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

**CMake files.** The analyzer reads `CMakeLists.txt` to find the source files of each
executable and library target. It also reads `ament_target_dependencies`, component
registration and `rosidl_generate_interfaces`.

**Connections.** The analyzer matches publishers to subscriptions, service servers to
clients and action servers to clients across all nodes. It resolves absolute and
relative names with their namespaces, applies the remappings of the launch file, and
reports endpoints that have no partner.

Each launch file gets its own folder under `packages/lf-analysis/<package>/`, with the
files listed under [Output structure](../reference/cli.md#output-structure):
`system.json`, one JSON file per node, the launch graph, and the
[graphs of the system](../guides/inspect.md) under `viz/`. `colcon lf-analyze` run on
its own draws the graphs, as SVG and PDF or in one format with `--format svg` or
`--format pdf`. `colcon lf` skips them and writes the launch graph alone.

### What the analyzer cannot see

The analyzer sees only what the source states. Each pattern it cannot see has a hazard
code, listed with its full message in
[Diagnostic Codes](../reference/diagnostic-codes.md) and with its fix in
[What to Change in Your Code](../guides/change-your-code.md). A warning is printed when
the analyzer runs, and generation goes on. An error stops `colcon lf-generate` until
you change the code or list the hazard code under
[`acknowledged_hazards`](../reference/execution-yaml.md#acknowledged_hazards) in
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

### What rcllf refuses { #what-rcllf-refuses }

Other ROS 2 constructs would break the guarantees. The Analyze step reports each one
with a diagnostic code, and the Generate step stops when the code is an error.
[What to Change in Your Code](../guides/change-your-code.md) gives the fix for each
construct. Two common cases:

- A service client that waits for its response inside a callback
  ([RCLLF-H009](../reference/diagnostic-codes.md#rcllf-h009)).
- An action server that sends feedback or a result from a thread of its own
  ([RCLLF-H011](../reference/diagnostic-codes.md#rcllf-h011)).

## The generated program { #the-generated-program }

`colcon lf-generate` writes one `.lf` file per launch file, and a colcon package
under `packages/lf-generated/` that builds it. The package is named
`lf_generated_<package>_<system>` by the
[naming rule](../reference/cli.md#generated-package-names): `pubsub_example` and
`bringup.launch.py` give `lf_generated_pubsub_example_bringup`. Each run writes the
`.lf` file again, so edits to it are lost. The reaction bodies are C++ and run on the C
runtime of LF (the LF target `CCpp`). They call your callbacks through the binding
`ros2_lf_binding`, a library that the program is linked with.

### How a node maps { #node-structure }

| In your ROS 2 system | In the generated program |
|---|---|
| Launch file | One program. Its main reactor is named after the stem of the launch file and holds the nodes. |
| Node class | A reactor with the name of the class. It holds the ports of the node and a `startup` reaction that binds the reactor to the running node. |
| Callback group | A reactor inside the node reactor. It holds the reactions of the group. A node without explicit callback groups gets one such reactor, `<Class>_DefaultGroup`. Explicit groups follow the [callback group rules](#callback-groups). |
| Timer | An LF `timer` with the analyzed period as offset and as period. `execution.yaml` can set another offset or period ([Timer start offsets and periods](../reference/execution-yaml.md#timer-start-offsets-and-periods)). |
| Callback | A reaction. Its body calls the callback through the binding and passes the [reaction ID](#reaction-ids), for example `RID_PublisherNode_timer_callback`. |
| Admitted topic edge | An output port on the publisher and an input port on the subscriber, both named `corr_e<N>`, and a connection between them. |
| Topic edge that is not admitted | A port on each side, named after the topic, and a connection between them. |
| Service, action | Ports and connections, see [Services](#service-reactions) and [Actions](#action-reactions). |
| Parameter | No LF element. The node reads its parameters as in stock ROS 2. |

The main reactor creates the node reactors and connects them. This is the one of
`Bringup.lf`, the program generated for `pubsub_example`:

```lf
main reactor Bringup {
    publisher_node = new PublisherNode()
    subscriber_node = new SubscriberNode()

    publisher_node.corr_e0 -> subscriber_node.corr_e0
}
```

The instance names are the node names of the launch file, turned into valid LF
identifiers. [Your First LF Run](../tutorials/first-run.md#4-generate) reads the
publisher reactor of the same file line by line.

### Topics, services and actions { #communication-primitives }

ROS 2 still carries every message over DDS, and each callback gets its message from
its DDS reader. The LF connections carry counts. LF runs every reaction at a *tag*: a
logical time plus a microstep, a counter that orders events at the same logical time.
A count tells the receiving reaction how many messages belong to its tag, so the
reaction runs the callback once per message. Every connection has a
[declared delay d](../guarantees/index.md#why-after-delays-are-a-let-style-contract-not-a-latency-measurement),
zero by default. The
[`after_delay` key](../reference/execution-yaml.md#the-after-delay-default) sets
another value.

| ROS 2 primitive | What it becomes |
|---|---|
| Topic, admitted edge | The publisher's reaction runs your callback and sends the number of publishes over an LF connection without `after`. The subscriber's reaction applies the delay d: it runs the callback once per publish at logical time `T + d`, each time with the message of that publish. |
| Topic, edge that is not admitted | The publisher's reaction sends a trigger over an LF connection with `after d`. The subscriber's reaction takes the message that DDS has delivered by then, which can be a [stale message or none](../guarantees/delivery.md#stale-or-no-message). |
| Service | Three reactions and two LF connections with `after d`. |
| Action | One LF connection for each of the seven kinds of action message. |

The connections of services, of actions and of topic edges that are not admitted
carry the delay as an LF `after`. The default `after 0` delivers one microstep later
at the same logical time.

#### Services { #service-reactions }

All ports of a service carry counts and are named after the service. The client must
send with `async_send_request` and a response callback.

| Reaction | Reactor | Runs when | What it does |
|---|---|---|---|
| Send | client | the callback that sends the request runs, for example a timer callback | Calls your callback, then writes the number of requests it sent to the port `<svc>_req`. |
| Handle | server | `<svc>_req` has a count | Runs your service callback once per counted request and writes the number of responses to `<svc>_resp`. |
| Response | client | `<svc>_resp` has a count | Runs your response callback once per counted response. |

These are the two connections in the main reactor of `service_example`:

```lf
service_example_service_client.process_data_req -> service_example_service_server.process_data_req after 0
service_example_service_server.process_data_resp -> service_example_service_client.process_data_resp after 0
```

With the default `after 0`, a request sent at tag `(T, m)` is handled at `(T, m+1)`,
and the response callback runs at `(T, m+2)`. All three run at the same logical time.

A client that waits for the response inside a callback is refused with
[RCLLF-H009](../reference/diagnostic-codes.md#rcllf-h009). The response arrives as a
later LF event, so the wait would never end.

#### Actions { #action-reactions }

An action has seven kinds of message: the goal, result and cancel requests, the goal,
result and cancel responses, and feedback. Each kind is a port that carries a count.
The reaction that ran a sending callback adds the number of sends to the port of that
kind. A port therefore has a value only when a send happened, and the receiving
reaction takes exactly that many messages. A message that does not arrive is reported
as lost.

The connections for the goal request and the goal response use the delay d. The other
five use a fixed `after 1 msec`, which also keeps the request and response reactions
free of cycles without delay.

### Reaction IDs { #reaction-ids }

A reaction ID (RID) is an integer that names one pair of node and callback. A reaction
passes its RID to the binding, and the binding calls the callback that belongs to it.
The log of a run names each callback with its RID, as in `Bound timer RID 0`. The
generated header `lf/include/ros2_lf_reaction_ids.h` lists them:

```c
#define RID_PublisherNode_timer_callback 0
#define RID_SubscriberNode_topic_callback 1
#define RID_COUNT 2
```

## Callback groups { #callback-groups }

A ROS 2 callback group tells the executor which callbacks may run at the same time.
The generator turns each callback group into reactors inside the node reactor, so that
the callbacks that may overlap under a `MultiThreadedExecutor` may overlap under rcllf
too.

| ROS 2 group | Reactors | Effect |
|---|---|---|
| `MutuallyExclusive` | One reactor for the group. All callbacks of the group are reactions of this reactor. | LF never runs two reactions of one reactor at the same time, so the callbacks of the group never overlap. At a shared tag they run in the order of declaration. |
| `Reentrant` | One reactor for each timer and each subscription callback of the group. | The callbacks of the group can run in parallel with each other. |
| No group given | One reactor, `<Class>_DefaultGroup`, for every timer, subscription, service and action without an explicit group. | The same as `MutuallyExclusive`, like the default callback group of rclcpp. |

Service and action callbacks of a `MutuallyExclusive` group, or of no group, go into
the reactor of the group, next to its timers and subscriptions. Those of a `Reentrant`
group go into one extra reactor per group, `<Class>_<Group>Sa`, whose reactions never
overlap. The request, response, goal, feedback and result reactions of a service or an
action share state, so they stay in one reactor.

Two callbacks in different reactors run in parallel when both of these hold:

- The program has two or more LF worker threads. The key
  [`workers`](../reference/execution-yaml.md#workers) sets the number. When it is
  unset, the LF runtime picks the number from the cores of the host and the shape of
  the program.
- No connection orders the two reactions at that tag. A reaction that reads what
  another one writes always runs after it.

Two reactors behave like two callback groups under a `MultiThreadedExecutor`. The
order of two callbacks that run in parallel is not fixed, and it can differ between
two runs. Member variables that both callbacks use need the same protection as under a
`MultiThreadedExecutor`. The tag of each callback is fixed, and so is the order of two
callbacks that a connection links, by the
[rule for ties at one tag](#ties-at-the-same-logical-tag).

### One run of a callback at a time { #the-self-concurrency-restriction }

A Reentrant group in ROS 2 also lets one callback run twice at the same time, for
example the same subscription callback on two threads with two messages. In LF a
reaction runs at most once per tag, and a reactor runs one of its reactions at a time.
Each callback is one reaction in one reactor, so it runs at most once at a time, and a
callback with two messages handles them one after the other.

The generator prints a warning for every callback of a Reentrant group:

```text
UserWarning: Node 'CallbackGroupNode': reentrant callback 'timer_reentrant1a_callback' cannot be invoked concurrently with itself under LF (reactor instances are singletons). If parallel self-invocation is required, declare a reactor bank in your .lf source. See docs/start/how-it-works.md#reactor-bank-escape-hatch.
```

### Several copies of one callback { #reactor-bank-escape-hatch }

To run several copies of one callback in parallel, LF offers a reactor bank:
`workers = new[4] Worker()` creates four instances of one reactor, and different
instances can run in parallel at one tag. rcllf generates one instance per reactor, so
a bank means editing the generated `.lf` file by hand, and every `colcon lf-generate`
run overwrites that file. The callback must then also work as one of several instances
and keep no member variable that all instances share.

## What decides the order of callbacks

A timer callback runs at its tag `T`. A subscription callback that a message of this
timer callback triggers runs at `T + d` or later. The connections of the generated
`.lf` file encode this order across tags, independent of any executor policy.

### Ties at the same logical tag { #ties-at-the-same-logical-tag }

LF orders the reactions that are due at one tag in two steps.

1. Dependencies come first. A reaction that reads a port runs after the reaction that
   writes this port, whatever order the two were declared in. A connection between two
   reactors therefore always orders the two reactions at its ends.
2. The order of declaration decides between two reactions of one reactor that no
   dependency orders. The reaction declared first runs first. The generator declares
   the timer reactions of a node before its subscription reactions, and each of the
   two groups in the order of the C++ source. `reaction_order: subscriptions_first` in
   `execution.yaml` declares the subscription reactions first
   ([Reaction order at one tag](../reference/execution-yaml.md#reaction-order-at-one-tag)).

Two reactions of different reactors that no dependency orders stay unordered. They may
run at the same time on different worker threads, or one after the other in either
order. With `workers: 1` they run one after the other, in an order that the scheduler
picks and that lies outside rcllf's guarantees. A connection between them fixes the
order.

For your code this means the following.

- Moving a subscription callback above another one in the `.cpp` file changes which of
  the two runs first at a shared tag. The same holds for two timer callbacks.
- `reaction_order` changes whether timers or subscriptions of a node run first.
- Neither changes the order of two callbacks that a connection links.

## What happens at run time

The generated program sets up ROS 2 before the LF scheduler starts.

1. It constructs every node of the system. Your constructors run and create timers,
   subscriptions, services and actions as in stock ROS 2.
2. It waits until DDS discovery has settled. Logical time zero is set after this
   wait, so the first tag does not fall into the discovery phase.
3. At the start tag each node reactor binds its node: the binding matches every timer,
   subscription, service and action of the node to its RID and logs a `Bound` line for
   each.

The nodes are constructed and never spun. The LF scheduler runs every callback through
the binding, in place of an `rclcpp::Executor`. This is the path of one message on the
admitted edge of `pubsub_example`:

```text
LF scheduler
    │  runs the timer reaction at tag T
    v
timer_callback()             your code, unchanged
    │  publisher_->publish(msg)      a normal DDS publish, counted by the binding
    v
the timer reaction sends the number of publishes over an LF connection
    v
reaction of the subscriber at tag T + d
    v
topic_callback(msg)          your code, unchanged, once per publish, with that message
```

What changes is the caller of the callback: an executor calls it when its `spin()`
loop finds the message, and the LF scheduler calls it at a tag that the program fixes.
A subscription callback that publishes triggers the next callbacks in the same way, so
a chain of callbacks can have any length.

Compared with stock ROS 2, this changes:

- **A timer fires first one period after the start of the program**, and then at every
  period: a 500 ms timer fires at 500 ms, 1000 ms, 1500 ms and so on after the start
  tag. A stock ROS 2 timer fires first one period after its creation. A start offset
  under [`timers`](../reference/execution-yaml.md#timer-start-offsets-and-periods) in
  `execution.yaml` moves the first tick.
- **One publish, one delivery.** On an
  [admitted edge](../guarantees/delivery.md#when-it-applies), each publish runs the
  subscriber's callback once, with the message of that publish. The log reports a
  message that does not arrive in time. An edge that is not admitted, for example one
  whose publish comes from a service handler, is a *legacy edge*: its callback takes
  the message that DDS has delivered by the time the callback runs.
- **The node clock shows logical time.** Before every reaction the binding sets the
  [ROS clock of every node](../guarantees/index.md#clocknow-after-conversion) to the
  current logical time. Two callbacks at the same logical time read the same value from
  `now()`, however long the callbacks before them took.
- **One process by default.** All nodes of a launch file run in one process.
  [`--federate`](../guides/federation.md) splits the program into several processes,
  the federates. The RTI coordinates logical time between them, so the order of
  callbacks stays the one of the single process. A split program differs only in the
  [coordination of logical time](../guarantees/index.md#the-three-coordination-regimes)
  between the processes.

This stays the same:

- Your node classes, callbacks, message types and launch files. rcllf builds a copy of
  the node sources and never edits the originals.
- DDS carries every message. rcllf decides when the callback that takes the message
  runs.
- The timing. The wall-clock time at which a callback runs, and how long it takes,
  depend on the operating system and the CPU load.

## Relation to real-time ROS 2 work

Real-time ROS 2 work makes the timing of callbacks predictable.
[Casini et al.](../guarantees/index.md#references) give a response-time analysis of
ROS 2 processing chains under reservation-based scheduling.
[PiCAS](https://doi.org/10.1109/RTAS52030.2021.00028) replaces the default rclcpp
executor with priority-driven, chain-aware scheduling, and
[TIDE](https://doi.org/10.3390/electronics13091658) does the same for micro-ROS. The
[LITES 2025 survey](https://drops.dagstuhl.de/entities/document/10.4230/LITES.11.1.1)
covers the field.

These approaches bound latency and fix the order of callbacks within one executor,
while the events of different nodes stay unordered. rcllf does the reverse: it fixes
the order and the data across nodes and leaves the timing to the scheduler. The two
approaches complement each other.

The declared delay of a connection follows the idea of
[Logical Execution Time (LET)](../guarantees/index.md#what-let-is). Under LET a value
becomes visible at a time the program fixes, whenever the code that computed it
finished.

The nearest precedent for rcllf is the work of
[Menard et al.](../guarantees/index.md#references) on Adaptive AUTOSAR. It
implements AUTOSAR components as reactors to remove the nondeterministic message
order of the middleware. That work needs an application and a transport built for it.
rcllf converts existing ROS 2 code. [Bateni et al.](../guarantees/index.md#references)
catalogue the sources of nondeterminism in distributed cyber-physical systems, which is
the background for running a system as several processes under a
[central coordinator](../guarantees/index.md#regime-2-federated-centralized).

## Next

- [The tutorials](../tutorials/index.md) are eleven ROS 2 systems in order, from a
  single timer to a braking system with a simulator. Each adds one construct.
- [Run rcllf on Your Workspace](../guides/run-on-your-workspace.md) takes a package or
  a workspace of yours through the steps.
- [Time, Order and Guarantees](../guarantees/index.md) states each guarantee with its
  conditions and its limits.
