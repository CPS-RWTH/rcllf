# The Generated Program

`colcon lf-generate` writes one `.lf` file per launch file, and all reactors of the
system are in it: the reactors of each node, the ports and what they carry, and the
reactions for topics, services and actions. The generator derives the names in the
file, such as `corr_e0` and `stub_t`, from your ROS 2 names by fixed rules.

Each run writes the file again, so edits to it are lost. The reaction bodies are C++
and run on the C runtime of LF (the LF target `CCpp`). The excerpts below come from
`Bringup.lf`, the program generated for `pubsub_example`; `...` marks omitted lines. The
publisher reactor of the same file is read line by line in
[Your First LF Run](../getting-started/first-lf-run.md#3-generate).

## Node structure { #node-structure }

| In your ROS 2 system | In the generated program |
|---|---|
| Node class | A reactor with the name of the class. It holds the ports of the node and a `startup` reaction that binds the reactor to the running node. |
| Callback group | A reactor inside the node reactor. It holds the reactions of the group. A node without explicit callback groups gets one such reactor, `<Class>_DefaultGroup`. Explicit groups follow the [callback group rules](callback-groups.md). |
| Timer | An LF `timer` with the analyzed period as offset and as period. The first tick comes one period after the start, as in rclcpp. `execution.yaml` can set another offset or period ([Timer start offsets and periods](../features/execution-config.md#timer-start-offsets-and-periods)). |
| Callback | A reaction. Its body calls the callback through the binding and passes the [reaction ID](architecture.md#reaction-ids), for example `RID_PublisherNode_timer_callback`. |
| Admitted topic edge | An output port on the publisher and an input port on the subscriber, both named `corr_e<N>`, and a connection between them. |
| Topic edge that is not admitted | A port on each side, named after the topic, and a connection between them. |
| Service, action | Ports that carry counts, see [Service reactions](#service-reactions) and [Action reactions](#action-reactions). |
| Parameter | No LF element. The node reads its parameters as in stock ROS 2. |

### Names in the generated code

rcllf leaves the messages on DDS, as in stock ROS 2: each callback gets its message
from its DDS reader. The LF ports carry counts. A count tells the receiving reaction
how many messages belong to its tag, so the reaction runs the callback once per
message.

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
  outcome such as `LOST`, see [Missing Messages](../features/missing-messages.md).
- `rcllf_bound` is an input of every callback group reactor. The node reactor sets it
  once the node is bound. Every callback reaction reads it, so no callback runs
  before its node is bound.
- `ingress_wake` and `ingress_drain` are two LF actions of every callback group
  reactor. Through them the binding hands requests that arrive from outside the
  program to an LF worker thread. These are requests to the parameter, lifecycle and
  type description services of the node
  ([Ingress capacity](../features/execution-config.md#ingress-capacity)).

### The subscriber side of an admitted edge

The drain reaction of `SubscriberNode` carries out
[publication correspondence](../features/correspondence.md) for the edge. It reads the
port `corr_e0`, and with the LF action `corr_drain_e0` it schedules itself again when
records are due at a later tag:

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

## Main reactor { #main-reactor }

The main reactor creates the node reactors and connects them:

```lf
main reactor Bringup {
    publisher_node = new PublisherNode()
    subscriber_node = new SubscriberNode()

    publisher_node.corr_e0 -> subscriber_node.corr_e0
}
```

- The instance names are the node names of the launch file, turned into valid LF
  identifiers.
- The connection of an admitted topic edge has no `after`. The subscriber applies the
  declared delay d of the edge when it runs the callback.
- The connections of services, of actions and of topic edges that are not admitted
  carry the
  [declared delay](time-and-coordination.md#why-after-delays-are-a-let-style-contract-not-a-latency-measurement)
  as an LF `after`. The default is `after 0`, which is one microstep later at the same
  logical time. The
  [`after_delay` key](../features/execution-config.md#the-after-delay-default) sets
  another value.

## Service reactions { #service-reactions }

A service becomes three reactions and two connections. All its ports are counted
ports named after the service. The client must send with `async_send_request` and a
response callback.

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

With the default `after 0` the server handles a request one microstep after the client
sent it. The response callback runs one microstep after that. All three run at the
same logical time.

A client that waits for the response inside a callback is refused with
[RCLLF-H009](../reference/diagnostic-codes.md#rcllf-h009). The response arrives as a
later LF event, so the wait would never end.

## Action reactions { #action-reactions }

An action has seven kinds of message: the goal, result and cancel requests, the goal,
result and cancel responses, and feedback. Each kind is a counted port. The reaction
that ran a sending callback adds the number of sends to the port of that kind. A port
therefore has a value only when a send happened, and the receiving reaction takes
exactly that many messages. A message that does not arrive is reported as lost.

The connections for the goal request and the goal response use the delay d of the
link, `after 0` by default. The other five use a fixed `after 1 msec`. This also keeps
the request and response reactions free of cycles without delay.

These are the reactions of `action_example`, the program of
[Example 5, Actions](../examples/action-example.md). The last column lists the ports on
which a reaction reports sends.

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

## Names { #name-handling }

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

## Next

- [Callback Groups](callback-groups.md) describes the reactors for explicit callback
  groups.
- [Binding Internals](../reference/ros2-lf-binding.md) documents the functions that
  the reaction bodies call.
- [Code Structure](../reference/code-structure.md#module-layout) lists the modules of
  the generator.
