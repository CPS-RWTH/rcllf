# A Multi-Package System

`system_bringup` has one launch file that includes the launch files of the timer,
publish-and-subscribe, service and parameter examples. It puts some of them into a
namespace, switches parts on and off with launch arguments and hands a parameter file
to an included launch file. rcllf turns the whole launch tree into one LF program with
the same nodes and the same names.

## What the package holds

`launch/system_bringup.launch.py` declares five launch arguments: `namespace`
(default `robot_1`), `use_sim`, `use_multi_service`, `use_action_full` and
`use_reentrant_fanout` (all default `false`). With the defaults it starts six nodes:

- **In a namespaced group** (`PushRosNamespace(namespace)`): `pubsub_example`
  (publisher and subscriber) and `timer_example`, so the topic becomes
  `/robot_1/sensor_data`.
- **At the root:** `service_example` (server and client) and `parameter_example`,
  included with a `params_file` argument that points to
  `config/system_params.yaml` (`robot_name: "system_robot"`, `max_speed: 3.0`).
- **Only with an argument set to `true`:** a `sim_timer` node (`use_sim`), and the
  `multi_service_example`, `action_full_example` and `reentrant_fanout_example`
  launch files.

## Run with stock ROS 2

The default container start builds only the examples marked "yes" in the
[overview](index.md). Select this package with `ENTRYPOINT_PACKAGES`, which also builds
the packages it starts:

```bash
docker compose run --rm -e ENTRYPOINT_PACKAGES="system_bringup" dev \
  ros2 launch system_bringup system_bringup.launch.py
```

Six processes start:

```text
[timer_node-3] [INFO] [...] [robot_1.timer_node]: Timer node started.
[service_server_node-4] [INFO] [...] [service_example.service_server]: Service server ready on 'process_data'
[parameter_node-6] [INFO] [...] [parameter_node]: robot_name: system_robot
[parameter_node-6] [INFO] [...] [parameter_node]: Parameter node started.
[publisher_node-1] [INFO] [...] [robot_1.publisher_node]: Publishing: temp=20.0, humidity=40.0, pressure=1013.0
[subscriber_node-2] [INFO] [...] [robot_1.subscriber_node]: I heard: temp=20.0, humidity=40.0, pressure=1013.0
[timer_node-3] [INFO] [...] [robot_1.timer_node]: Timer tick: 0
[parameter_node-6] [INFO] [...] [parameter_node]: Robot: system_robot, Max speed: 3.000000
[service_client_node-5] [INFO] [...] [service_example.service_client]: Sending request: method='sum', 4 values
[service_server_node-4] [INFO] [...] [service_example.service_server]: Request: method='sum', 4 values
[service_client_node-5] [INFO] [...] [service_example.service_client]: Result: 6.00, success=true, message='Computed sum'
```

`parameter_node.launch.py` takes the file as its `params_file` argument, so the node
loads `system_params.yaml` and prints `robot_name: system_robot`. Its own
`config/params.yaml` holds `ros2_lf_robot`.

## Run under rcllf

Start the dev container with the same selection and without the `ros2 launch` line.
Inside it:

```bash
cd packages
colcon lf --package system_bringup && source install/setup.bash
ros2 lf launch system_bringup system_bringup
```

The Analyze step prints `6 nodes, 1 topics, 1 services, 0 actions`. All six nodes run
in one generated program:

```text
Launching LF-controlled system: system_bringup/system_bringup
  Package: lf_generated_system_bringup_systembringup
  Launch file: lf_systembringup.launch.py
...
[SystemBringup-1] [INFO] [...] [ros2_lf_binding]: Bound timer RID 0 (PublisherNode::timer_callback, period 500000000 ns)
[SystemBringup-1] [INFO] [...] [ros2_lf_binding]: Bound subscription RID 1 (SubscriberNode::topic_callback, topic 'sensor_data', resolved '/robot_1/sensor_data', take_mode=skip timeout_ms=100)
[SystemBringup-1] [INFO] [...] [ros2_lf_binding]: Bound timer RID 2 (TimerNode::timer_callback, period 1000000000 ns)
[SystemBringup-1] [INFO] [...] [ros2_lf_binding]: Bound service server RID 3 (ServiceServerNode::handle_process_data, service 'process_data')
[SystemBringup-1] [INFO] [...] [ros2_lf_binding]: Bound srv_send RID 4 (ServiceClientNode::timer_callback, period 1000000000 ns)
[SystemBringup-1] [INFO] [...] [ros2_lf_binding]: Bound service client RID 5 (ServiceClientNode::process_data_response_callback, service 'process_data')
[SystemBringup-1] [INFO] [...] [ros2_lf_binding]: Bound timer RID 6 (ParameterNode::timer_callback, period 1000000000 ns)
[SystemBringup-1] [INFO] [...] [robot_1.publisher_node]: Publishing: temp=20.0, humidity=40.0, pressure=1013.0
[SystemBringup-1] [INFO] [...] [robot_1.subscriber_node]: I heard: temp=20.0, humidity=40.0, pressure=1013.0
[SystemBringup-1] [INFO] [...] [robot_1.publisher_node]: Publishing: temp=21.0, humidity=41.0, pressure=1014.0
[SystemBringup-1] [INFO] [...] [robot_1.timer_node]: Timer tick: 0
[SystemBringup-1] [INFO] [...] [parameter_node]: Robot: system_robot, Max speed: 3.000000
[SystemBringup-1] [INFO] [...] [service_example.service_client]: Sending request: method='sum', 4 values
[SystemBringup-1] [INFO] [...] [robot_1.subscriber_node]: I heard: temp=21.0, humidity=41.0, pressure=1014.0
[SystemBringup-1] [INFO] [...] [service_example.service_server]: Request: method='sum', 4 values
[SystemBringup-1] [INFO] [...] [service_example.service_client]: Result: 6.00, success=true, message='Computed sum'
```

The seven `Bound` lines list the callbacks of the six nodes. Their order can change
from run to run. The nodes log the same lines as in the stock run.

## What to look at

- **The launch tree the analyzer read.** In
  `lf-analysis/system_bringup/system_bringup/system.json`, `launch_graph.root` is
  `system_bringup.launch.py`. Its `arguments` list holds the five launch arguments
  with their defaults. Its `includes` and `groups` hold the included launch files,
  with one group for the namespace `robot_1` around the pubsub and timer includes.
- **Resolved names.** `nodes` has six keys. Each is the full name of a node with its
  namespace, for example `/robot_1/publisher_node` and
  `/service_example/service_server`. `communication.topics` lists
  `/robot_1/sensor_data`, with the namespace applied.
- **Conditions take the default values.** The Analyze step evaluates each condition
  with the default values of the launch arguments. `use_sim` is `false`, so `nodes`
  holds neither `sim_timer` nor the nodes of the three optional includes.

## Convert with another launch argument

Pass a launch argument to the Analyze step with
[`--launch-arg`](../reference/cli.md#colcon-lf-analyze), in the form that
`ros2 launch` takes:

```bash
colcon lf --package system_bringup --launch-arg use_sim:=true
```

The Analyze step then finds `sim_timer` as a seventh node. The generated program keeps
the value given at conversion, so another value needs another conversion.

## Acknowledging a hazard

The optional include `action_full_example` holds an action server that sends results
from a thread of its own. rcllf reports this with
[RCLLF-H011](../reference/diagnostic-codes.md#rcllf-h011) and refuses to generate the
system. The check reads the node sources of both branches of a launch condition, so it
reports the server although the include is off by default.

The package therefore ships the file `lf/system_bringup.execution.yaml` with these
lines:

```yaml
acknowledged_hazards:
  - RCLLF-H011
```

A code under `acknowledged_hazards` lets generation go on, and the construct stays
unsupported. When the system is converted with `use_action_full:=true`, the generated
program refuses every send from that thread. It logs the first refused feedback and the
first refused result of each action as an error naming RCLLF-H011.

## Next

- Next: [Closed Loop with a Simulator](brake-fusion.md) runs eight nodes in a closed
  loop with a simulated vehicle.
- Going deeper:
  [What to Change in Your Code](../guides/porting-guide.md#launch-files) has the rules
  for launch files: what the analyzer can evaluate and what it cannot.
