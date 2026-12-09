# Talk to Nodes Outside rcllf

A converted system exchanges topics with stock ROS 2 nodes over DDS. A topic that a
converted node publishes needs nothing: a node outside subscribes to it as usual. A
topic that comes in from outside is declared in `execution.yaml`.

An *external topic* is a topic that a node of the system subscribes to and no node of
the system publishes, for example the output of a sensor driver, `ros2 topic pub` or a
rosbag. rcllf counts the publishes of the nodes inside the system only, so it needs the
declaration. Each message of an external topic then gets a logical time from its
arrival, or from its `header.stamp` when the topic is anchored at the stamp.

## Declare a topic external

List the topic under `external_topics` in an `execution.yaml`:

```yaml
external_topics:
  - /chatter
```

An entry is a topic name; `odom` and `/odom` name the same topic. Which messages come
from outside is a property of the launch file, so a package declares them in its
[package layer](../reference/execution-yaml.md#layers), as
`pubsub_example/lf/subscriber_node.execution.yaml` does for `/sensor_data`. A user file
can add topics to the package's list and keeps every topic the package declares.

A declared topic enters the program as a physical action: an LF event whose tag comes
from the wall clock when it is scheduled. rcllf's ingress thread takes each message
when it arrives and schedules the subscription's reaction at that time. The callback
runs once per message, in arrival order. Every arrival is traced as an
[`external_arrival`](../reference/trace-schema.md#fields-added-in-11-external-arrivals)
event.

### Generation refuses an undeclared topic

The declaration is required. When a node subscribes to a topic that no node of the
system publishes and the topic is not listed, `colcon lf-generate` stops, because the
callback would never run. The error prints the lines to add:

```text
  Error: node 'callback_group_node' (class CallbackGroupNode) subscribes to '/chatter', which no node in this system publishes. Under rcllf its callback would never be dispatched.
  Refusing to generate instead of dropping their messages silently. If the messages come from outside the system (a driver, 'ros2 topic pub', a rosbag), declare the topic(s) external in /workspace/packages/src/callback_group_example/lf/callback_group_node.execution.yaml:
    external_topics:
      - /chatter
```

Validation of the `external_topics` list refuses:

- a value that is not a list of strings or `topic:` mappings;
- a name that no subscription uses;
- a name that some node of the system publishes. On such a topic rcllf delivers only
  the messages of the system's own publishers and counts those of any other writer as
  `UNRESOLVED`
  ([Several publishers into one subscription](../guarantees/delivery.md#several-publishers-into-one-subscription)).

### How an external subscription behaves

- **Startup.** Before it fixes logical time zero, the program waits until every
  subscription has matched a publisher, up to
  [`ROS2_LF_DISCOVERY_TIMEOUT_MS`](../reference/environment-variables.md#ros2_lf_discovery_timeout_ms).
  External subscriptions are left out of that wait.
- **Requests from the callback.** An external callback may send a service request or an
  action goal. The server's reaction then runs at the same tag.
- **Lifecycle nodes.** A lifecycle node may create its external subscription in
  `on_configure` and drop it in `on_cleanup`. As under stock ROS 2, messages sent while
  the node holds no subscription are lost.
- **Fast mode.** In [fast mode](simulation.md#fast-mode) logical time runs ahead of
  the wall clock, and a message lands at the next free tag. Feed external topics only
  to a program that runs in real time.
- **Take mode and `maxwait_ms`.** Neither acts on an external subscription, because
  rcllf has already taken the message when the reaction runs. `colcon lf-generate` and
  `colcon lf-configure` warn about a `maxwait_ms` on one. The environment overrides
  leave external subscriptions out, and their startup `WARN` says how many. A
  `take_mode: block` on one is refused at generation, with the lines that fix it:

```text
Error: take_mode 'block' on node 'callback_group_node' (binding key CallbackGroupNode) for external topic '/chatter', set by --exec-config /workspace/block.yaml (defaults). An external_topics message enters as an LF physical action that the binding has already taken when the reaction runs, so there is nothing to wait for and 'block' cannot apply. Set it to skip for this subscription:
    subscriptions:
      callback_group_node:
        /chatter:
          take_mode: skip
```

## Anchoring a topic at `header.stamp` { #anchoring-a-topic-at-headerstamp }

A plain entry gives each message the logical time of its arrival, so the tag depends on
transport delay. A topic whose messages carry a `header.stamp` can be anchored at the
stamp instead. Its reaction then runs at a tag computed from when the sample was taken.
The same input gives the same tags in every run, which puts the topic inside
[the claim](../guarantees/index.md#the-determinism-claim):

```yaml
external_topics:
  - topic: /scan
    anchor: stamp
    delay_ns: 200000000           # T: late when arrival > header.stamp + T
    ingress_reserve_ns: 50000000  # time for the take and the insert (default 0)
    grid_ns: 10000000             # tags rounded up to this grid (default 1)
    basis: measured p99 lateness 83 ms, plus one 100 ms period
```

`delay_ns` and `basis` are required. `delay_ns` depends on the sensor and the setup, so
you choose it; `basis` records where the value came from. The three constants are
integers in nanoseconds, each at most 2^60, and `grid_ns` is at least 1. A user layer
that gives a `topic:` mapping replaces the package's anchor for that topic.

A stamp-anchored topic has two requirements:

- The message type carries a `std_msgs/Header` named `header`. The program checks it
  at startup.
- The program runs in real time. `colcon lf-generate --fast` refuses the system, and a
  launch-time `-f true` exits with code 3.

rcllf applies these rules to each message, in order:

1. **Late is decided on arrival.** A message that arrives after
   `header.stamp + delay_ns` is refused as `late`. A message that arrives exactly at
   that time is on time.
2. **The tag is fixed by the stamp.** An on-time message is inserted at
   `start + ceil((header.stamp - start) + delay_ns + ingress_reserve_ns, grid_ns)`,
   microstep 0, where `start` is the start tag.
3. **The insert can still fail.** A tag at or before the current tag is refused as
   `overrun`: taking and inserting the message took longer than `ingress_reserve_ns`.
   A tag after the stop tag is refused as `after_stop`. A tag that the LF runtime does
   not schedule because the program is stopping is `refused`.
4. **Two on-time messages in one grid cell collide.** Neither runs, so the result does
   not depend on which arrived first.

Each message ends with one of these dispositions, recorded as one
[`external_arrival`](../reference/trace-schema.md#fields-added-in-15-stamp-anchored-arrivals)
trace event. At shutdown the program prints the counts per topic.

| Disposition | Meaning |
|---|---|
| `admitted` | Inserted at its tag; the callback runs. |
| `late` | Arrived after `header.stamp + delay_ns`. |
| `overrun` | Its tag had already passed when it was inserted. |
| `collision` | Another on-time message of the topic fell into the same grid cell. |
| `after_stop` | Its tag lies after the stop tag. |
| `refused` | The program was stopping. |
| `tf_mixed_stamps` | A `/tf` message whose transforms carry different stamps ([External `/tf`](#external-tf)). |

## External `/tf` { #external-tf }

`/tf` from outside the system, for example a bag or a robot driver in another process,
reaches the tf2 Buffer of a [tf2 lookup](synchronizers-and-tf2.md#tf2-lookups) as a
stamp-anchored external topic when `execution.yaml` declares it:

```yaml
external_topics:
  - topic: /tf
    anchor: stamp
    delay_ns: 50000000            # late when arrival > stamp + delay_ns
    basis: the driver publishes each transform within 20 ms of its stamp
```

A `tf2_msgs/TFMessage` has no header of its own. Its anchor is the common stamp of
`transforms[*].header.stamp`, and the message is then handled like any stamp-anchored
topic. A message whose transforms carry different stamps is refused whole: it is
counted, logged and traced as `tf_mixed_stamps` (disposition 7 of `external_arrival`),
and rcllf never splits it or picks one of the stamps. An empty message is refused the
same way.

`/tf_static` follows the same rule when declared. Its publishers use `transient_local`
QoS, and a static transform sent again keeps its old stamp. A static transform older
than `delay_ns` when the system starts is therefore `late` and never reaches the tf2
Buffer. Where that matters, broadcast static frames from a node of the system.

The
[Resolved Configuration Model](https://github.com/CPS-RWTH/rcllf/blob/main/docs/internals/resolved-model.md)
records the decision for each listener topic as `topic:/tf#provenance`:

| Case | Record |
|---|---|
| A node of the system publishes the topic | `extracted`, `source: in_system` |
| The topic is declared with an anchor | `explicitly_configured`, `source: external`, the declared anchor keys and `tf_rule: common_stamp_or_tf_mixed_stamps` |
| Neither | an unresolved RCLLF-R002 record, `source: external_undeclared` |

## Record and replay { #record-and-replay }

rcllf can record the stamp-anchored external messages that entered a generated program
and feed them to the same program again later. This works for any stamp-anchored
external topic. The recording holds the inputs of the run, the messages and their
tags; the replay runs the callbacks again on them. The shipped packages have no
stamp-anchored topic, so no example exercises this.

- [`RCLLF_PLANT_RECORD=<dir>`](../reference/environment-variables.md#rcllf_plant_record)
  writes, per stamp-anchored external topic, one `ext.<topic>.jsonl` file and one
  `run.jsonl`. Each line of the topic file holds one message, its disposition and its
  tag. Nothing is written when the variable is unset or empty.
- [`RCLLF_PLANT_REPLAY=<dir>`](../reference/environment-variables.md#rcllf_plant_replay)
  runs the same generated program against such a recording.
  The program takes no stamp-anchored messages from DDS. It inserts every recorded
  `admitted` message at its recorded tag, and it stops at the recorded stop tag.
- If the recording does not fit the program, the replay stops. A `replay_failed`
  record appears in the JSON log (a log record, not a trace event), and the terminal
  shows `rcllf replay: FAILED: <why>`.

## Next steps

- [execution.yaml](../reference/execution-yaml.md): every other key of the configuration file.
- [Simulate a plant](simulation.md): a simulator stepped by a node of the system.
