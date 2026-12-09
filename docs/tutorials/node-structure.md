# Lifecycle, Components, Callback Groups

Run a managed lifecycle node, a composable node and a node with several callback
groups, as stock ROS 2 and under rcllf. The three runs show who activates a lifecycle
node, who loads a component and which callbacks may overlap in the generated program.

Run the commands in the dev container (`docker compose run --rm dev`), from the colcon
workspace:

```bash
cd packages && source install/setup.bash
```

The first start of the dev container builds `lifecycle_example`. For
`component_example` and `callback_group_example`, leave the container and start it
again with both selected, then go to `packages/` and source the workspace:

```bash
docker compose run --rm -e ENTRYPOINT_PACKAGES="component_example callback_group_example" dev
```

## Lifecycle nodes: `lifecycle_example` { #lifecycle_example }

`lifecycle_example` is a managed lifecycle node that creates its timer when it is
activated. When the generated program starts, rcllf connects each timer and
subscription of a node to its reaction, and the log calls this binding. rcllf binds the
timers and subscriptions that exist at that moment, so the generated program
configures and activates a lifecycle node before it binds the node's timer.

- **Node:** `LifecycleExampleNode` extends `rclcpp_lifecycle::LifecycleNode`.
- **State callbacks:** `on_configure`, `on_activate`, `on_deactivate`, `on_cleanup`.
- **Publisher and timer:** `on_configure` creates the publisher, and `on_activate`
  starts the 1 s timer.

### Run as stock ROS 2

```bash
ros2 launch lifecycle_example lifecycle_node.launch.py
```

```text
[lifecycle_node-1] [INFO] [...] [lifecycle_node]: LifecycleExampleNode has been created
[lifecycle_node-1] [INFO] [...] [lifecycle_node]: LifecycleExampleNode has been configured
[lifecycle_node-1] [INFO] [...] [lifecycle_node]: LifecycleExampleNode has been activated
[lifecycle_node-1] [INFO] [...] [lifecycle_node]: Publishing: 'Lifecycle tick: 0'
[lifecycle_node-1] [INFO] [...] [lifecycle_node]: Publishing: 'Lifecycle tick: 1'
```

The node's `main()` calls `configure()` and `activate()`. Then a tick is published
every second.

### Run under rcllf

```bash
colcon lf --package lifecycle_example && source install/setup.bash
ros2 lf launch lifecycle_example lifecycle_node
```

```text
[LifecycleNode-1] [INFO] [...] [lifecycle_node]: LifecycleExampleNode has been configured
[LifecycleNode-1] [INFO] [...] [lifecycle_node]: LifecycleExampleNode has been activated
[LifecycleNode-1] [INFO] [...] [ros2_lf_binding]: Lifecycle node 'LifecycleExampleNode': configured and activated before binding
[LifecycleNode-1] [INFO] [...] [ros2_lf_binding]: Bound timer RID 0 (LifecycleExampleNode::timer_callback, period 1000000000 ns)
[LifecycleNode-1] [INFO] [...] [lifecycle_node]: Publishing: 'Lifecycle tick: 0'
[LifecycleNode-1] [INFO] [...] [lifecycle_node]: Publishing: 'Lifecycle tick: 1'
```

The first two lines come from the node's own state callbacks. The third line comes
from rcllf and says that it made both transitions: the generated program creates the
node itself in place of `main()` and configures and activates it at start. After that
the timer is bound, and a tick is published every second.

In `lf-analysis/lifecycle_example/lifecycle_node/system.json` the node has `base_class`
`rclcpp_lifecycle::LifecycleNode` and lists its four state callbacks under
`lifecycle_callbacks`.

### A node that something else activates

Set `auto_transition: false` for the node in `execution.yaml` when a supervisor node or
`ros2 lifecycle set` activates it. The node then stays idle, and its callbacks run only
while it is active.
[Lifecycle auto-transition](../reference/execution-yaml.md#lifecycle-auto-transition)
has the setting, and [Lifecycle nodes](../guides/change-your-code.md#lifecycle-nodes)
states what a transition at run time does.

## Components: `component_example` { #component_example }

`component_example` is a composable node. Under stock ROS 2 a `component_container`
process loads it from a shared library. Under rcllf the generated program loads the
library itself and runs the node like any other node, so no container process starts.

- **Node:** `ComponentNode` with an `explicit ComponentNode(const rclcpp::NodeOptions&)`
  constructor and a 1 s timer that publishes on `component_output`.
- **Registration:** `RCLCPP_COMPONENTS_REGISTER_NODE(component_example::ComponentNode)`.
- **CMake:** `add_library()` and `rclcpp_components_register_nodes()`.
- **Launch:** a `ComposableNodeContainer` that loads the component.

### Run as stock ROS 2

```bash
ros2 launch component_example component_node.launch.py
```

```text
[component_container-1] [INFO] [...] [component_container]: Load Library: /workspace/packages/install/component_example/lib/libcomponent_node.so
[component_container-1] [INFO] [...] [component_node]: ComponentNode has been started
[INFO] [launch_ros.actions.load_composable_nodes]: Loaded node '/component_node' in container '/component_container'
[component_container-1] [INFO] [...] [component_node]: Publishing: 'Component tick: 0'
[component_container-1] [INFO] [...] [component_node]: Publishing: 'Component tick: 1'
```

The container loads the component, which publishes a tick every second.

### Run under rcllf

```bash
colcon lf --package component_example && source install/setup.bash
ros2 lf launch component_example component_node
```

```text
Launching LF-controlled system: component_example/component_node
  Package: lf_generated_component_example_componentnodesystem
  Launch file: lf_componentnodesystem.launch.py
...
[ComponentNodeSystem-1] [INFO] [...] [lf_component_manager]: Found 1 component instance(s) to load
[ComponentNodeSystem-1] [INFO] [...] [lf_component_manager]: Load Library: /workspace/packages/install/component_example/lib/libcomponent_node.so
[ComponentNodeSystem-1] [INFO] [...] [component_node]: ComponentNode has been started
[ComponentNodeSystem-1] [INFO] [...] [lf_component_manager]: Loaded component_example::ComponentNode as 'ComponentNode' (id=1)
[ComponentNodeSystem-1] [INFO] [...] [ros2_lf_binding]: Bound timer RID 0 (ComponentNode::timer_callback, period 1000000000 ns)
[ComponentNodeSystem-1] [INFO] [...] [component_node]: Publishing: 'Component tick: 0'
[ComponentNodeSystem-1] [INFO] [...] [component_node]: Publishing: 'Component tick: 1'
```

The `lf_component_manager` lines replace the `component_container` lines of the stock
run. After them the timer is bound, and the node publishes the same ticks.

- **The component manager.** `lf_component_manager` is the part of the rcllf binding
  that loads component libraries inside the generated program. It creates the node
  without adding it to an executor, so the LF runtime alone calls the node's
  callbacks. [How rcllf Works](../start/how-it-works.md#the-generated-program) shows
  the parts of the generated program.
- **What the analyzer read.** In
  `lf-analysis/component_example/component_node/system.json` the node `component_node`
  has `is_component` `true` and `qualified_name` `component_example::ComponentNode`.
  Its `launch_graph` entry records the container, `component_container`.

## Callback groups: `callback_group_example` { #callback_group_example }

`callback_group_example` is one node whose callbacks sit in MutuallyExclusive and
Reentrant callback groups. Under rcllf three rules decide which callbacks may overlap:

1. Callbacks of one MutuallyExclusive group never overlap.
2. Callbacks of a Reentrant group may run in parallel with each other.
3. One callback never runs in parallel with itself.

Rules 1 and 2 are the rules of stock ROS 2. Rule 3 differs: under stock ROS 2 a
Reentrant callback can run in parallel with itself.

The node has seven callbacks, six timer callbacks and one subscription callback. They
sit in one MutuallyExclusive group, two Reentrant groups and the node's default group.
All six timers have a 500 ms period and a CPU-busy body. Every callback prints
`[name] tick N start` and `[name] tick N end` around the busy work, so the log shows
which callbacks overlap.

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

### Run as stock ROS 2

```bash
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

### Run under rcllf

```bash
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
[reactor bank](../start/how-it-works.md#reactor-bank-escape-hatch), a set of copies of
one reactor, as the last sentence of the warning says.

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

### How the groups map to LF

In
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

[How rcllf Works](../start/how-it-works.md#callback-groups) has the full mapping
rules.

## Next

[Sensor Fusion](sensor-fusion.md) adds two `message_filters` synchronizers that pair
messages from two topics.
