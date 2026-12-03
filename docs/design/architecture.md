# Architecture

rcllf builds the generated program from a ROS 2 workspace in four steps, Analyze,
Configure, Generate and Build. The program then calls your callbacks in an order that
a few rules decide, and it sets up ROS 2 before its first tag. All of this is
described for a program that runs as one process. A program split into several
processes differs only in the
[coordination of logical time](time-and-coordination.md#the-three-coordination-regimes)
between the processes.

```text
ROS 2 sources        Analyze               Configure              Generate              Build              Run
(C++ and launch) ──> colcon lf-analyze ──> colcon lf-configure ──> colcon lf-generate ──> colcon lf-build ──> ros2 lf launch
                     system.json           execution.yaml         <Stem>.lf, package    lfc, binding       LF scheduler
```

The four steps run without manual work and leave the source of your nodes unchanged.
The program that runs is an LF program: `lfc` compiles it, and it is linked with the
binding, the library through which LF reactions call your ROS 2 callbacks. The LF
scheduler calls every callback in place of an `rclcpp::Executor`.

## What decides the order of callbacks

### Across tags

Each connection between two nodes has a
[declared delay d](time-and-coordination.md#why-after-delays-are-a-let-style-contract-not-a-latency-measurement).
A timer callback runs at its tag `T`. A subscription callback that a message of this
timer callback triggers runs at `T + d` or later. The connections of the generated
`.lf` file encode this order, independent of any executor policy.

### Ties at the same logical tag

LF orders the reactions that are due at one tag in two steps.

1. Dependencies come first. A reaction that reads a port runs after the reaction that
   writes this port, whatever order the two were declared in. A connection between two
   reactors therefore always orders the two reactions at its ends.
2. The order of declaration decides between two reactions of one reactor that no
   dependency orders. The reaction declared first runs first. The generator declares
   the timer reactions of a node before its subscription reactions, and each of the
   two groups in the order of the C++ source. `reaction_order: subscriptions_first` in
   `execution.yaml` declares the subscription reactions first
   ([Reaction order at one tag](../features/execution-config.md#reaction-order-at-one-tag)).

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

### The tag at which the receiver runs

A sender runs at tag `(t, m)`, where `m` is the microstep. With a delay of 0 the
receiver runs at these tags.

| Connection | Tag of the receiver |
|---|---|
| LF connection without `after` | `(t, m)` |
| LF connection with `after 0` | `(t, m+1)` |
| Admitted edge between two nodes of one process | `(t, m)`, because the edge is an LF connection without `after` |
| Admitted edge from a node to itself | `(t, m+1)` or later |
| Admitted edge between two federates | `(t, m+1)` or later |
| Edge that is not admitted | `(t, m+1)` or later, because the edge keeps `after 0` |

With a delay d above 0 the receiver runs at logical time `t + d`.

The table gives the tag of the callback. On an edge that is not admitted the LF
connection carries only the trigger, and the message travels over DDS. The callback
then takes what DDS has delivered by its tag, which can be a
[stale message or none](../features/missing-messages.md#stale-or-no-message).

## The four steps

### 1. Analyze

`colcon lf-analyze` reads the launch files (Python, XML and YAML), the C++ sources of
the nodes and the `CMakeLists.txt` of the package, as listed in
[What the Analyzer Reads](extraction.md). It runs nothing. It resolves the topic,
service and action connections between the nodes, including namespaces and
remappings, and writes one `system.json` per launch file. Every later step reads this
file.

### 2. Configure

`colcon lf-configure` writes [`config/execution.yaml`](../features/execution-config.md)
next to `system.json`. In this file you set delays, worker threads, timer offsets and
per-subscription settings, as in the [Configure Execution](../guides/configure-execution.md)
guide.

### 3. Generate

`colcon lf-generate` turns `system.json` and `execution.yaml` into an LF program and a
colcon package that builds it. The package is named `lf_generated_<package>_<system>`
by the [naming rule](../reference/cli.md#generated-package-names). For
`pubsub_example` and `bringup.launch.py` this is
`lf_generated_pubsub_example_bringup`.

Each node becomes a [reactor](lf-generation.md#node-structure) that binds the node at
the start tag. It contains one reactor per [callback group](callback-groups.md), which
holds the timer and subscription reactions. A `main` reactor creates the node reactors
and connects them.

#### Reaction IDs { #reaction-ids }

A reaction ID (RID) is an integer that names one pair of node and callback. The
generated LF program and the binding refer to a callback by this number alone. A
reaction passes its
RID to the binding, and the binding calls the callback that belongs to it. The
generated header for `pubsub_example` is `lf/include/ros2_lf_reaction_ids.h`:

```c
#define RID_PublisherNode_timer_callback 0
#define RID_SubscriberNode_topic_callback 1
#define RID_COUNT 2
```

RIDs are assigned in this order, a rule recorded with its reasons in
[ADR 0002](adr/0002-rid-assignment.md).

1. Nodes, in the order of `system.json`.
2. Inside a node, timer callbacks before subscription callbacks. With
   `reaction_order: subscriptions_first` the subscription callbacks come first.
3. Inside each of the two groups, the order of the C++ source.
4. Service and action reactions of the node come last.

The RIDs stay the same from one generation to the next as long as the order of nodes
in `system.json` and the order of methods in the `.cpp` files stay the same.

#### How ROS 2 primitives map { #communication-primitives }

| ROS 2 primitive | What it becomes |
|---|---|
| Topic, admitted edge | The publisher's reaction runs your callback and sends the number of publishes over an LF connection without `after`. A reaction of the subscriber runs the callback once per publish at tag `t + d`, each time with the message of that publish. See [Publication Correspondence](../features/correspondence.md). |
| Topic, edge that is not admitted | The publisher's reaction sends a trigger over an LF connection with `after d`. The subscriber's reaction takes the message that DDS has delivered by then. |
| Service | Three reactions: the client sends, the server handles, the client runs its response callback. Two LF connections with `after d` link them. With d = 0 a request sent at `(T, m)` is handled at `(T, m+1)`, and the response callback runs at `(T, m+2)`. See [Service reactions](lf-generation.md#service-reactions). |
| Action | One LF connection for each of the seven kinds of action message: goal, result and cancel requests, their three responses, and feedback. The goal request and the goal response use the delay d. The other five use a fixed `after 1 msec`. See [Action reactions](lf-generation.md#action-reactions). |

#### Output layout { #output-layout }

`colcon lf-generate` writes into two folders under `packages/`. For `pubsub_example`
and `bringup.launch.py`:

```text
lf-analysis/pubsub_example/bringup/
├── system.json, resolved_model.json, exec_config.json, ...   ← analysis results
└── lf/
    ├── Bringup.lf                         ← LF program
    └── include/ros2_lf_reaction_ids.h     ← RID macros
lf-generated/lf_generated_pubsub_example_bringup/   ← self-contained colcon package
├── CMakeLists.txt                ← runs lfc, links ros2_lf_binding
├── package.xml
├── system.json, exec_config.json, correspondence.json
├── lf/
│   ├── Bringup.lf                ← copy of the LF program
│   └── include/ros2_lf_reaction_ids.h
├── launch/
│   ├── lf_bringup.launch.py      ← what `ros2 lf launch pubsub_example bringup` runs
│   └── rcllf_timer_offsets.py
└── src/
    ├── ros2_lf_startup.cpp       ← start-up before LF's main()
    ├── ros2_lf_reaction_ids_init.cpp   ← fills the RID table
    ├── node_factories.cpp        ← builds the non-component nodes
    ├── nodes/pubsub_example/     ← copies of the node sources, compiled in
    └── rcllf_trace_build_info.cpp
```

### 4. Build

`colcon lf-build` builds the generated package with colcon. The `CMakeLists.txt` of
the package runs `lfc --no-compile` when CMake configures. This turns `<Stem>.lf` into
C sources under `build/lf_generated_<package>_<system>/lf-src/src-gen/`. CMake then
compiles these sources together with the files under `src/`, which include the copies
of your node sources, into one executable and links it with `ros2_lf_binding`.

## Run

### How the program starts

The generated program sets up ROS 2 before the LF scheduler starts.

1. It constructs every node of the system. Your constructors run and create timers,
   subscriptions, services and actions as in stock ROS 2.
2. It waits until DDS discovery has settled. Logical time zero is set after this
   wait, so the first tag does not fall into the discovery phase.
3. At the start tag each node reactor binds its node. The binding matches every timer,
   subscription, service and action of the node to its RID. It matches timers by their
   exact period in nanoseconds, subscriptions by topic name, services by service name
   and actions by type.

The nodes are constructed and never spun. The LF scheduler runs every timer and
subscription through the binding, and ROS 2 runs none of them on its own.

The binding logs every match. These lines are from a run of `pubsub_example`:

```text
[ros2_lf_binding]: Bound timer RID 0 (PublisherNode::timer_callback, period 500000000 ns)
[ros2_lf_binding]: ros2_lf_bind_node(PublisherNode): 1 timer(s), 0 subscription(s), 0 service(s), 0 client(s) bound
[ros2_lf_binding]: Bound subscription RID 1 (SubscriberNode::topic_callback, topic 'sensor_data', resolved '/sensor_data', take_mode=skip timeout_ms=100)
[ros2_lf_binding]: ros2_lf_bind_node(SubscriberNode): 0 timer(s), 1 subscription(s), 0 service(s), 0 client(s) bound
```

### How one message travels

After the start the LF scheduler calls every callback. This is the path of one message
on the admitted edge of `pubsub_example`:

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

The message travels over DDS, and your code stays unchanged. What changes is the
caller of the callback: an executor calls it when its `spin()` loop finds the message,
and the LF scheduler calls it at a tag that the program fixes.

A subscription callback that publishes triggers the next callbacks in the same way, so
a chain of callbacks can have any length. Before every reaction the binding sets the
[ROS clock of every node](time-and-coordination.md#clocknow-after-conversion) to the
current logical time.

## Next

- [What the Analyzer Reads](extraction.md) describes the Analyze step.
- [The Generated Program](lf-generation.md) shows the LF code for nodes, services and
  actions.
- [Binding Internals](../reference/ros2-lf-binding.md) documents the C API of the
  binding, and [Code Structure](../reference/code-structure.md#module-layout) lists
  where each part lives in the repository.
