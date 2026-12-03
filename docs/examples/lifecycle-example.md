# Lifecycle Nodes

`lifecycle_example` is a managed lifecycle node that creates its timer when it is
activated. When the generated program starts, rcllf connects each timer and
subscription of a node to its reaction, and the log calls this binding. rcllf binds the
timers and subscriptions that exist at that moment, so the generated program
configures and activates a lifecycle node before it binds the node's timer.

## What the package holds

- **Node:** `LifecycleExampleNode` extends `rclcpp_lifecycle::LifecycleNode`.
- **State callbacks:** `on_configure`, `on_activate`, `on_deactivate`, `on_cleanup`.
- **Publisher and timer:** `on_configure` creates the publisher, and `on_activate`
  starts the 1 s timer.

## Run with stock ROS 2

The first start of the dev container builds this package:

```bash
docker compose run --rm dev ros2 launch lifecycle_example lifecycle_node.launch.py
```

```text
[lifecycle_node-1] [INFO] [...] [lifecycle_node]: LifecycleExampleNode has been created
[lifecycle_node-1] [INFO] [...] [lifecycle_node]: LifecycleExampleNode has been configured
[lifecycle_node-1] [INFO] [...] [lifecycle_node]: LifecycleExampleNode has been activated
[lifecycle_node-1] [INFO] [...] [lifecycle_node]: Publishing: 'Lifecycle tick: 0'
[lifecycle_node-1] [INFO] [...] [lifecycle_node]: Publishing: 'Lifecycle tick: 1'
```

The node's `main()` configures and activates the node. Then a tick is published every
second.

## Run under rcllf

Inside the dev container (`docker compose run --rm dev`):

```bash
cd packages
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
from rcllf and says that it made both transitions. After that the timer is bound, and
a tick is published every second.

## What to look at

- **Who activates the node.** In the stock run the node's `main()` calls
  `configure()` and `activate()`. The generated program creates the node itself in
  place of `main()` and makes both transitions at start.
- **A node that something else activates.** Set `auto_transition: false` for the node
  in `execution.yaml` when a supervisor node or `ros2 lifecycle set` activates it. The
  node then stays idle, and its callbacks run only while it is active.
- **What the analyzer read.** In
  `lf-analysis/lifecycle_example/lifecycle_node/system.json` the node has `base_class`
  `rclcpp_lifecycle::LifecycleNode` and lists its four state callbacks under
  `lifecycle_callbacks`.

## Next

- Next: [Components](component-example.md) adds a composable node that is loaded from
  a shared library.
- Going deeper:
  [Lifecycle auto-transition](../features/execution-config.md#lifecycle-auto-transition)
  in the `execution.yaml` reference has the setting and what a transition at run time
  does.
