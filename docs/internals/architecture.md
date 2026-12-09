# Architecture

Look up which files each step of rcllf writes, how the generator numbers and names
what it emits, and how the generated program binds the nodes at its start. The user
view of the same steps is [How rcllf Works](../start/how-it-works.md), and
[Code Structure](code-structure.md) lists where each part lives in the repository.

## The steps and their files

```text
ROS 2 sources        Analyze               Configure              Generate              Build              Run
(C++ and launch) ──> colcon lf-analyze ──> colcon lf-configure ──> colcon lf-generate ──> colcon lf-build ──> ros2 lf launch
                     system.json           execution.yaml         <Stem>.lf, package    lfc, binding       LF scheduler
```

`colcon lf-analyze` writes one folder per launch file under
`packages/lf-analysis/<package>/`. The fields of `system.json` are listed in
[system.json](system-json.md), the files in
[Output structure](../reference/cli.md#output-structure).

### Output layout { #output-layout }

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

### Build

`colcon lf-build` builds the generated package with colcon. The `CMakeLists.txt` of
the package runs `lfc --no-compile` when CMake configures. This turns `<Stem>.lf` into
C sources under `build/lf_generated_<package>_<system>/lf-src/src-gen/`. CMake then
compiles these sources together with the files under `src/`, which include the copies
of your node sources, into one executable and links it with `ros2_lf_binding`.

## Reaction IDs { #reaction-ids }

The generated LF program and the [binding](binding.md) refer to a callback by its
reaction ID (RID) alone. RIDs are assigned in this order, a rule recorded with its
reasons in [ADR 0002](adr/0002-rid-assignment.md).

1. Nodes, in the order of `system.json`.
2. Inside a node, timer callbacks before subscription callbacks. With
   `reaction_order: subscriptions_first` the subscription callbacks come first.
3. Inside each of the two groups, the order of the C++ source.
4. Service and action reactions of the node come last.

The RIDs stay the same from one generation to the next as long as the order of nodes
in `system.json` and the order of methods in the `.cpp` files stay the same.

## Names in the generated code { #name-handling }

The generator derives the names in the `.lf` file from the ROS 2 names by fixed rules.

| ROS 2 name | LF name | Example |
|---------------|------------|---------|
| Node class name | Name of the node reactor | `PublisherNode` → `PublisherNode` |
| Callback group | Name of the group reactor | default group → `PublisherNode_DefaultGroup` |
| Node name in the launch file | Instance name, a valid LF identifier | `/robot_1/publisher_node` → `robot_1_publisher_node` |
| Admitted topic edge | Port `corr_e<N>` of type `rcllf_corr_t` | edge 0 on `/sensor_data` → `corr_e0` |
| Topic edge that is not admitted | Port named after the topic, of type `stub_t` | `/ns/sensor_data` → `ns_sensor_data` |
| Service or action name | Stem of the port names, from the full declared name. Two names that give the same stem stop generation. | `/rebind/fib` → `rebind_fib_goal_req` |
| Timer callback | Timer name | `timer_callback` → `t_timer_callback` |
| Stem of the launch file | Name of the main reactor | `bringup.launch.py` → `Bringup` |

When the name of the main reactor equals the name of a node class, `System` is added.
`callback_group_node.launch.py` gives the main reactor `CallbackGroupNodeSystem`,
because `CallbackGroupNode` is a class. The name of the
[generated package](../reference/cli.md#generated-package-names) follows the same
rule.

The types and helper elements of the generated code:

- `stub_t` is the type of a **counted port**. The value is an `int32_t` number. It
  says how many requests, responses or publishes the sending reaction made at this
  tag. The receiving reaction runs its callback once per count. Services, actions
  and topic edges that are not admitted use counted ports.
- `rcllf_corr_t` is the type of the port of an admitted edge. The value holds the
  number of the edge and the number of publishes at this tag. The publishing reaction
  sets the port only when its callback published.
- `corr_e<N>` is the port of the admitted edge with number N. The file
  `correspondence.json` in the generated package lists the edges with their numbers.
- A **publish record** is what the binding keeps for each publish on an admitted
  edge. It identifies the message by its publisher and its sequence number.
- The **drain reaction** is the subscriber's reaction for an admitted edge. It takes
  the publish records that are due at its tag and runs the callback once per record.
- The **join** is the step in which the drain reaction pairs a publish record with
  the message that DDS delivered. A record whose message is not there ends with an
  outcome such as `LOST`, see [Missing Messages](../guarantees/delivery.md#when-a-message-is-missing).
- `rcllf_bound` is an input of every callback group reactor. The node reactor sets it
  once the node is bound. Every callback reaction reads it, so no callback runs
  before its node is bound.
- `ingress_wake` and `ingress_drain` are two LF actions of every callback group
  reactor. Through them the binding hands requests that arrive from outside the
  program to an LF worker thread. These are requests to the parameter, lifecycle and
  type description services of the node
  ([Ingress capacity](../reference/execution-yaml.md#ingress-capacity)).

## The subscriber side of an admitted edge

The drain reaction of `SubscriberNode` carries out
[publication correspondence](../guarantees/delivery.md) for the edge. It reads the
port `corr_e0`, and with the LF action `corr_drain_e0` it schedules itself again when
records are due at a later tag. The excerpt is from `Bringup.lf`, the program generated
for `pubsub_example`; `...` marks omitted lines:

```lf
reactor SubscriberNode_DefaultGroup {
    input corr_e0: rcllf_corr_t
    input rcllf_bound: stub_t
    logical action corr_drain_e0
    ...
    reaction(corr_drain_e0, corr_e0) rcllf_bound -> corr_drain_e0 {=
        ...
            w = ros2_lf_corr_drain(self, 0, RID_SubscriberNode_topic_callback, "sensor_data");
        ...
    =}
```

The connection of an admitted topic edge has no `after`. The drain reaction applies the
declared delay d of the edge when it runs the callback.

## The tag at which the receiver runs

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
[stale message or none](../guarantees/delivery.md#stale-or-no-message).

## Action reactions { #action-reactions }

These are the reactions of `action_example`. The last column lists the ports on which
a reaction reports sends.

| Reaction | Reactor | Runs when | Reports sends on |
|----------|------|---------|--------|
| `action_goal_send` | client | timer | `goal_req` |
| `action_goal_server` | server | `goal_req` | `goal_resp`, `feedback`, `result` |
| `action_result_server` | server | `result_req` | `result` |
| `action_cancel_server` | server | `cancel_req` | `cancel_resp`, `feedback`, `result` |
| step timer | server | timer | `feedback`, `result` |
| `action_shutdown` | server | `shutdown` | `feedback`, `result` |
| `action_goal_cb` | client | `goal_resp` | `goal_req`, `result_req`, `cancel_req` |
| `action_feedback` | client | `feedback` | `goal_req`, `result_req`, `cancel_req` |
| `action_result_cb` | client | `result` | `goal_req`, `result_req`, `cancel_req` |
| `action_cancel_cb` | client | `cancel_resp` | `goal_req`, `result_req`, `cancel_req` |

## How the binding matches callbacks at the start

At the start tag each node reactor binds its node. The binding matches every timer,
subscription, service and action of the node to its RID. It matches timers by their
exact period in nanoseconds, subscriptions by topic name, services by service name and
actions by type. ROS 2 runs none of them on its own.

The binding logs every match. These lines are from a run of `pubsub_example`:

```text
[ros2_lf_binding]: Bound timer RID 0 (PublisherNode::timer_callback, period 500000000 ns)
[ros2_lf_binding]: ros2_lf_bind_node(PublisherNode): 1 timer(s), 0 subscription(s), 0 service(s), 0 client(s) bound
[ros2_lf_binding]: Bound subscription RID 1 (SubscriberNode::topic_callback, topic 'sensor_data', resolved '/sensor_data', take_mode=skip timeout_ms=100)
[ros2_lf_binding]: ros2_lf_bind_node(SubscriberNode): 0 timer(s), 1 subscription(s), 0 service(s), 0 client(s) bound
```
