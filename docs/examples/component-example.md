# Components

`component_example` is a composable node. Under stock ROS 2 a `component_container`
process loads it from a shared library. Under rcllf the generated program loads the
library itself and runs the node like any other node, so no container process starts.

## What the package holds

- **Node:** `ComponentNode` with an `explicit ComponentNode(const rclcpp::NodeOptions&)`
  constructor and a 1 s timer that publishes on `component_output`.
- **Registration:** `RCLCPP_COMPONENTS_REGISTER_NODE(component_example::ComponentNode)`.
- **CMake:** `add_library()` and `rclcpp_components_register_nodes()`.
- **Launch:** a `ComposableNodeContainer` that loads the component.

## Run with stock ROS 2

The default container start builds only the examples marked "yes" in the
[overview](index.md). Select this package with `ENTRYPOINT_PACKAGES`:

```bash
docker compose run --rm -e ENTRYPOINT_PACKAGES="component_example" dev \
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

## Run under rcllf

Start the dev container with the same selection and without the `ros2 launch` line.
Inside it:

```bash
cd packages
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

## What to look at

- **The component manager.** `lf_component_manager` is the part of the rcllf binding
  that loads component libraries inside the generated program. It creates the node
  without adding it to an executor, so the LF runtime alone calls the node's
  callbacks.
- **What the analyzer read.** In
  `lf-analysis/component_example/component_node/system.json` the node `component_node`
  has `is_component` `true` and `qualified_name` `component_example::ComponentNode`.
  Its `launch_graph` entry records the container, `component_container`.

## Next

- Next: [Callback Groups](callback-group-example.md) adds MutuallyExclusive and
  Reentrant groups, which decide which callbacks may overlap.
- Going deeper: [Architecture](../design/architecture.md) shows the parts of the
  generated program and how the binding loads your nodes.
