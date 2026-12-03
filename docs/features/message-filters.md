# message_filters Synchronizers

A node that fuses two topics with a two-input `message_filters::Synchronizer` and the
`ExactTime` or `ApproximateTime` policy converts without code changes. The real library
runs inside the node's LF reactions: each synchronizer input is an ordinary
subscription with its own reaction, and the library's policy and your callback run
inside it. rcllf fixes the order in which the policy sees its inputs, so a converted
run forms the same pairs every time.

[Example 9, Sensor Fusion](../examples/fusion-example.md) runs `fusion_example`, which
has an `ExactTime` and an `ApproximateTime` node over the same two topics. The
synchronizer in its `ExactFusionNode` is the supported form:

```cpp
sub_a_.subscribe(this, "fusion/a");
sub_b_.subscribe(this, "fusion/b");
sync_ = std::make_shared<message_filters::Synchronizer<SyncPolicy>>(
  SyncPolicy(10), sub_a_, sub_b_);
sync_->registerCallback(
  std::bind(&ExactFusionNode::sync_callback, this,
    std::placeholders::_1, std::placeholders::_2));
```

## What the converted synchronizer guarantees

The synchronizer sees its inputs in one fixed order in every run, so it forms the same
pairs and drops the same messages in every run. The order is:

1. by the logical time at which a message is delivered;
2. at one logical time, input 0 before input 1;
3. for one input, publication order.

Generation runs input 0 before input 1 whatever order the node creates its
subscriptions in.

The pairs can differ from those of a stock ROS 2 run. A stock run feeds the inputs in
wall-clock arrival order, which depends on executor scheduling and on how long other
callbacks take. The guarantee is that the converted synchronizer gives the same output
as `message_filters` 4.11.17 fed with the same messages in the order above.

## Requirements

The guarantee holds when the node meets all of these:

| Item | Requirement |
|---|---|
| Library | `message_filters` `4.11.17-*` and `rclcpp` `28.1.22-*`, any Debian build suffix |
| Shape | One `Synchronizer`, two plain `message_filters::Subscriber<M>` inputs, one `registerCallback`: the form [RCLLF-H003](../reference/diagnostic-codes.md#rcllf-h003) admits |
| Policy | `ExactTime` or `ApproximateTime` with the library defaults: age penalty 0.1, no `setMaxIntervalDuration`, no `setInterMessageLowerBound` |
| Queue size | A literal or a parameter that resolves to an integer of at least 1 |
| Inputs | Each input is an [admitted edge](correspondence.md), so its publisher is inside the converted system. Both inputs have the same `after` delay. |
| Burst | At most the edge's declared number of publishes per logical time; a message beyond it is reported, not compared |
| Timestamps | `header.stamp` is data. It may repeat, run backwards or collide across inputs. |

Two events show only at run time, so generation accepts the node and the guarantee
excludes a run in which either occurs:

- a lost message (a dropped message on an edge inside one process);
- a burst above the declared bound.

## What generation refuses

The analyzer reports every synchronizer outside the shape in
[Requirements](#requirements) as
[RCLLF-H003](../reference/diagnostic-codes.md#rcllf-h003), and generation refuses it:
rate bounds, three or more inputs, `LatestTime`, `Cache`, `TimeSequencer` and chained
filters. For a synchronizer of the supported shape, generation then checks the inputs.
When an input would arrive in wall-clock order, generation stops with RCLLF-H003 and one
of these reasons:

| Reason | Cause | What to do |
|---|---|---|
| `sync_input_legacy:external` | The input's publisher is outside the converted system, for example a single node launched on its own. | Convert a launch file that contains the publishers too. |
| `sync_input_legacy:<reason>` | The input is a legacy edge, for example with `transient_local` QoS or a publisher whose burst bound is unknown. | Fix the named reason on the edge ([When it applies](correspondence.md#when-it-applies), limit [L6](support-matrix.md#l6)). |
| `sync_input_delay_unequal` | The input links have different `after` delays, between the two inputs or between two publishers into one input, so a pair published at one logical time lands at two. | Give every input link the same delay. |

## How the guarantee is checked

The package `sync_oracle_showcase` feeds the library directly with the same messages
in the order above and compares its pairs with those of the converted synchronizer, on
corpora built to separate the policies' rules.

## Next steps

- [How the Guarantees Are Checked](../design/evidence.md#message-filters): the method,
  the reports of the comparison and the command that runs it.
- [BoundedNearestToAnchor Synchronizer](bna-synchronizer.md): the policy that rcllf
  ships, with a hard time window and a decision for every anchor message.
- [tf2 Lookups](tf2.md): transforms in a converted node.
