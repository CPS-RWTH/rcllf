# Callback Groups

`callback_group_example` is one node whose callbacks sit in MutuallyExclusive and
Reentrant callback groups. Under rcllf three rules decide which callbacks may overlap:

1. Callbacks of one MutuallyExclusive group never overlap.
2. Callbacks of a Reentrant group may run in parallel with each other.
3. One callback never runs in parallel with itself.

Rules 1 and 2 are the rules of stock ROS 2. Rule 3 differs: under stock ROS 2 a
Reentrant callback can run in parallel with itself.

## What the package holds

The node has seven callbacks, six timer callbacks and one subscription callback. They
sit in one MutuallyExclusive group, two Reentrant groups and the node's default group.
All six timers have a 500 ms period and a CPU-busy body.
Every callback prints `[name] tick N start` and `[name] tick N end` around the busy
work, so the log shows which callbacks overlap.

| Group | Type | Callbacks |
|-------|------|-----------|
| *(none, the node's default group)* | MutuallyExclusive | `timer_default_callback`, `chatter_callback` |
| `exclusive_group_` | MutuallyExclusive | `timer_exclusive1_callback`, `timer_exclusive2_callback` |
| `reentrant_group_1_` | Reentrant | `timer_reentrant1a_callback`, `timer_reentrant1b_callback` |
| `reentrant_group_2_` | Reentrant | `timer_reentrant2_callback` |

Under stock ROS 2 the node runs in a `MultiThreadedExecutor`. From
`src/callback_group_node.cpp`:

```cpp
exclusive_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
reentrant_group_1_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
reentrant_group_2_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);

timer_default_ = this->create_wall_timer(
  500ms, std::bind(&CallbackGroupNode::timer_default_callback, this));
timer_exclusive1_ = this->create_wall_timer(
  500ms, std::bind(&CallbackGroupNode::timer_exclusive1_callback, this), exclusive_group_);
timer_exclusive2_ = this->create_wall_timer(
  500ms, std::bind(&CallbackGroupNode::timer_exclusive2_callback, this), exclusive_group_);
timer_reentrant1a_ = this->create_wall_timer(
  500ms, std::bind(&CallbackGroupNode::timer_reentrant1a_callback, this), reentrant_group_1_);
timer_reentrant1b_ = this->create_wall_timer(
  500ms, std::bind(&CallbackGroupNode::timer_reentrant1b_callback, this), reentrant_group_1_);
timer_reentrant2_ = this->create_wall_timer(
  500ms, std::bind(&CallbackGroupNode::timer_reentrant2_callback, this), reentrant_group_2_);

subscription_ = this->create_subscription<std_msgs::msg::String>(
  "chatter", 10,
  std::bind(&CallbackGroupNode::chatter_callback, this, std::placeholders::_1));
```

## Run with stock ROS 2

The default container start builds only the examples marked "yes" in the
[overview](index.md). Select this package with `ENTRYPOINT_PACKAGES`:

```bash
docker compose run --rm -e ENTRYPOINT_PACKAGES="callback_group_example" dev \
  ros2 launch callback_group_example callback_group_node.launch.py
```

```text
[callback_group_node-1] [INFO] [...] [callback_group_node]: [reentrant_1b] tick 0 start
[callback_group_node-1] [INFO] [...] [callback_group_node]: [exclusive_2] tick 0 start
[callback_group_node-1] [INFO] [...] [callback_group_node]: [default] tick 0 start
[callback_group_node-1] [INFO] [...] [callback_group_node]: [reentrant_2] tick 0 start
[callback_group_node-1] [INFO] [...] [callback_group_node]: [reentrant_1a] tick 0 start
[callback_group_node-1] [INFO] [...] [callback_group_node]: [reentrant_1a] tick 0 end
[callback_group_node-1] [INFO] [...] [callback_group_node]: [reentrant_2] tick 0 end
[callback_group_node-1] [INFO] [...] [callback_group_node]: [exclusive_2] tick 0 end
[callback_group_node-1] [INFO] [...] [callback_group_node]: [exclusive_1] tick 0 start
[callback_group_node-1] [INFO] [...] [callback_group_node]: [default] tick 0 end
[callback_group_node-1] [INFO] [...] [callback_group_node]: [reentrant_1b] tick 0 end
[callback_group_node-1] [INFO] [...] [callback_group_node]: [exclusive_1] tick 0 end
```

Every 500 ms the callbacks start together. Only `exclusive_1` waits until
`exclusive_2`, from its own group, has ended. The order of the other lines differs
from run to run.

## Run under rcllf

Start the dev container with the same selection and without the `ros2 launch` line.
Inside it:

```bash
cd packages
colcon lf --package callback_group_example && source install/setup.bash
ros2 lf launch callback_group_example callback_group_node
```

The Generate step prints one `UserWarning` for each callback in a Reentrant group,
three in all:

```text
UserWarning: Node 'CallbackGroupNode': reentrant callback 'timer_reentrant1a_callback' cannot be invoked concurrently with itself under LF (reactor instances are singletons). If parallel self-invocation is required, declare a reactor bank in your .lf source. [...]
```

The warning states rule 3. LF has one instance of each reaction, so two runs of one
callback never overlap. A callback that must run in parallel with itself needs a
[reactor bank](../design/callback-groups.md#reactor-bank-escape-hatch), a set of
copies of one reactor, as the last sentence of the warning says.

The program then binds the seven callbacks and runs the six timer callbacks every
500 ms of logical time:

```text
[CallbackGroupNodeSystem-1] [INFO] [...] [ros2_lf_binding]: Bound timer RID 0 (CallbackGroupNode::timer_exclusive1_callback, period 500000000 ns)
...
[CallbackGroupNodeSystem-1] [INFO] [...] [ros2_lf_binding]: Bound subscription RID 6 (CallbackGroupNode::chatter_callback, topic 'chatter', resolved '/chatter', external_topics, dispatch on arrival)
[CallbackGroupNodeSystem-1] [INFO] [...] [callback_group_node]: [default] tick 0 start
[CallbackGroupNodeSystem-1] [INFO] [...] [callback_group_node]: [reentrant_2] tick 0 start
[CallbackGroupNodeSystem-1] [INFO] [...] [callback_group_node]: [exclusive_1] tick 0 start
[CallbackGroupNodeSystem-1] [INFO] [...] [callback_group_node]: [reentrant_1a] tick 0 start
[CallbackGroupNodeSystem-1] [INFO] [...] [callback_group_node]: [reentrant_1b] tick 0 start
[CallbackGroupNodeSystem-1] [INFO] [...] [callback_group_node]: [exclusive_1] tick 0 end
[CallbackGroupNodeSystem-1] [INFO] [...] [callback_group_node]: [reentrant_1a] tick 0 end
[CallbackGroupNodeSystem-1] [INFO] [...] [callback_group_node]: [reentrant_1b] tick 0 end
[CallbackGroupNodeSystem-1] [INFO] [...] [callback_group_node]: [default] tick 0 end
[CallbackGroupNodeSystem-1] [INFO] [...] [callback_group_node]: [reentrant_2] tick 0 end
[CallbackGroupNodeSystem-1] [INFO] [...] [callback_group_node]: [exclusive_2] tick 0 start
[CallbackGroupNodeSystem-1] [INFO] [...] [callback_group_node]: [exclusive_2] tick 0 end
```

The two `exclusive` callbacks never overlap, and the others run in parallel. The
groups therefore behave as in the stock run.

No node of the program publishes on `chatter`, so rcllf treats it as an external
topic, a topic whose messages come from outside the program. The `Bound subscription`
line marks it with `external_topics, dispatch on arrival`: its callback runs when a
message arrives.

## What to look at

- **The generated reactors.** In
  `lf-analysis/callback_group_example/callback_group_node/lf/CallbackGroupNodeSystem.lf`
  the node's reactor holds smaller reactors: one for each MutuallyExclusive group and
  one for each Reentrant callback. Simplified:

    ```text
    CallbackGroupNode
    ├── default_group              = CallbackGroupNode_DefaultGroup
    │   ├── timer t_timer_default_callback(500 msec, 500 msec)
    │   ├── physical action ext_chatter_callback        (chatter, from outside)
    │   ├── reaction(t_timer_default_callback)
    │   └── reaction(ext_chatter_callback)
    ├── exclusive_group            = CallbackGroupNode_ExclusiveGroup
    │   ├── timer t_timer_exclusive1_callback(500 msec, 500 msec)
    │   ├── timer t_timer_exclusive2_callback(500 msec, 500 msec)
    │   ├── reaction(t_timer_exclusive1_callback)
    │   └── reaction(t_timer_exclusive2_callback)
    ├── timer_reentrant1a_callback = CallbackGroupNode_TimerReentrant1aCallback
    ├── timer_reentrant1b_callback = CallbackGroupNode_TimerReentrant1bCallback
    └── timer_reentrant2_callback  = CallbackGroupNode_TimerReentrant2Callback
    ```

- **Why the groups hold.** Reactions of one reactor run one after the other, in the
  order in which the file declares them. This keeps the callbacks of a
  MutuallyExclusive group apart. Reactors that are not connected may run on different
  threads at the same logical time. This lets the Reentrant callbacks run in
  parallel.
- **A Reentrant group with one callback.** `reentrant_group_2_` holds one callback.
  Under rcllf it behaves like a MutuallyExclusive group, because the callback never
  overlaps with itself.
- **The message from outside.** `ext_chatter_callback` is a physical action, an LF
  event whose logical time comes from the wall clock at the moment the message
  arrives. The time of this callback therefore differs from run to run.
- **What the analyzer read.** In
  `lf-analysis/callback_group_example/callback_group_node/system.json` the node's
  `callback_groups` list has the four groups with their types. Each entry under
  `timers` and `subscribers` names its group in `callback_group`.

## Next

- Next: [Sensor Fusion](fusion-example.md) adds two `message_filters` synchronizers
  that pair messages from two topics.
- Going deeper: [Callback Groups](../design/callback-groups.md) has the full mapping
  rules.
