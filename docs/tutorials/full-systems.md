# Full Systems

Convert two complete systems: a launch tree that includes four packages, and an
emergency-braking loop of eight nodes around a simulated vehicle. The first shows that
rcllf turns a whole launch tree into one program, the second that the vehicle stops at
the same position in every run.

Run the commands in the dev container (`docker compose run --rm dev`), from the colcon
workspace:

```bash
cd packages && source install/setup.bash
```

## A multi-package system: `system_bringup` { #system_bringup }

`system_bringup` has one launch file that includes the launch files of the timer,
publish-and-subscribe, service and parameter examples. It puts some of them into a
namespace, switches parts on and off with launch arguments and hands a parameter file
to an included launch file. rcllf turns the whole launch tree into one LF program with
the same nodes and the same names.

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

### Run as stock ROS 2

The first start of the dev container does not build this package. Leave the container
and start it again with the package selected, which also builds the packages it
starts. Then go to `packages/` and source the workspace:

```bash
docker compose run --rm -e ENTRYPOINT_PACKAGES="system_bringup" dev
```

```bash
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

### Run under rcllf

```bash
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

### What the analyzer read

`lf-analysis/system_bringup/system_bringup/system.json` holds the launch tree:

- **The launch tree.** `launch_graph.root` is `system_bringup.launch.py`. Its
  `arguments` list holds the five launch arguments with their defaults. Its `includes`
  and `groups` hold the included launch files, with one group for the namespace
  `robot_1` around the pubsub and timer includes.
- **Resolved names.** `nodes` has six keys. Each is the full name of a node with its
  namespace, for example `/robot_1/publisher_node` and
  `/service_example/service_server`. `communication.topics` lists
  `/robot_1/sensor_data`, with the namespace applied.
- **Conditions take the default values.** The Analyze step evaluates each condition
  with the default values of the launch arguments. `use_sim` is `false`, so `nodes`
  holds neither `sim_timer` nor the nodes of the three optional includes.

[What to change in your code](../guides/change-your-code.md#launch-files) has the
rules for launch files: what the analyzer can evaluate and what it cannot.

### Convert with another launch argument

Pass a launch argument to the Analyze step with
[`--launch-arg`](../reference/cli.md#colcon-lf-analyze), in the form that
`ros2 launch` takes:

```bash
colcon lf --package system_bringup --launch-arg use_sim:=true
```

The Analyze step then finds `sim_timer` as a seventh node. The generated program keeps
the value given at conversion, so another value needs another conversion.

### Acknowledging a hazard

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

## Closed loop with a simulator: `brake_fusion` { #brake_fusion }

`brake_fusion` is an emergency-braking system of eight nodes that brakes a simulated
vehicle in front of an obstacle. The node code is the same under stock ROS 2 and under
rcllf. Under stock ROS 2 the vehicle stops at a different position from run to run.
Under rcllf it stops at the same position in every run.

### Scenario

A vehicle drives at 15 m/s towards an obstacle 40 m ahead. Full braking slows it by
8 m/s^2. The vehicle is a plant: a simulated physical system that the program runs in
a closed loop. Here the plant is a MuJoCo model that the `simulator` node advances in
steps of 1 ms.

- `simulator` steps the plant, publishes `/sim/state` and applies `/brake_cmd`
- `radar` and `radar2` (every 20 ms; `radar2` reads 0.5 m long) and `camera`
  (every 30 ms) measure the range; `wheel_speed` (every 10 ms) the speed
- `radar_tracker` smooths both radar streams into `/radar/track`
- `fusion` pairs radar track and camera messages with a `message_filters`
  ApproximateTime synchronizer and publishes the mean range
- `controller` (every 25 ms) computes the time to collision and commands a
  partial brake below 2.45 s and a full brake below 1.141 s

<a id="communication"></a>

```text
simulator --/sim/state--> radar, radar2, camera, wheel_speed
radar, radar2 --/radar/range--> radar_tracker --/radar/track--> fusion
camera --/camera/range--> fusion --/fused/range--> controller
wheel_speed --/wheel/speed--> controller --/brake_cmd--> simulator
```

### What the comparison shows

| | Stock ROS 2 (`t2_separate.launch.py`) | rcllf (`t2_approx.launch.py`) |
|---|---|---|
| Processes | one per node | one generated program |
| Message stamps | wall-clock time | logical time |
| Order of the two radars, pairs formed, input of each controller tick | depend on scheduling and on the time DDS takes | fixed by logical time |
| Stopping position | between 34.64 m and 36.49 m, differs from run to run | between 34.64 m and 36.49 m, the same in every run |

Every run must stop between 34.64 m and 36.49 m. This band follows from the vehicle
and controller parameters and from the sensing errors the controller is designed for.

### Run both versions

The first start of the dev container builds `brake_fusion`. Run the two versions one
after the other:

<div class="rlf-snippet-grid" markdown>

<div markdown>

**Stock ROS 2** (one process per node)

```bash
FASTDDS_BUILTIN_TRANSPORTS=UDPv4 \
  ros2 launch brake_fusion t2_separate.launch.py
```

</div>

<div markdown>

**rcllf** (one generated LF program)

```bash
colcon lf-analyze --package brake_fusion
colcon lf-generate \
  --system-json lf-analysis/brake_fusion/t2_approx/system.json \
  --exec-config src/brake_fusion/config/t2/subs.execution.yaml
colcon build --packages-select lf_generated_brake_fusion_t2approx
source install/setup.bash
FASTDDS_BUILTIN_TRANSPORTS=UDPv4 \
  ros2 launch lf_generated_brake_fusion_t2approx lf_t2approx.launch.py
```

</div>

</div>

`brake_fusion` has 22 launch files and several execution configs, all described in
its README (`packages/src/brake_fusion/README.md`). The rcllf commands convert one
launch file, so they run the steps one at a time. `--exec-config` names the execution
config of this comparison. It requires that all eleven topics between the nodes are
admitted edges, and it sets how long each subscription waits for its message.

To run both versions at the same time, give each shell its own `ROS_DOMAIN_ID`. The
two simulators then do not receive each other's messages.

The Generate step prints three `[INFO]` lines:

```text
    ! [INFO] RCLLF-H001 subscription '/brake_cmd' on node 'simulator': best_effort QoS reliability on admitted correspondence edge(s) /brake_cmd (controller -> simulator). Drops become missing outcomes, see the deadline hook (the subscription's requested-deadline-missed callback).
    ! [INFO] RCLLF-H001 subscription '/radar/range' on node 'radar_tracker': best_effort QoS reliability on admitted correspondence edge(s) /radar/range (radar -> radar_tracker), /radar/range (radar2 -> radar_tracker). Drops become missing outcomes, see the deadline hook (the subscription's requested-deadline-missed callback).
    ! [INFO] RCLLF-H001 subscription '/radar/track' on node 'fusion': best_effort QoS reliability on admitted correspondence edge(s) /radar/track (radar_tracker -> fusion). Drops become missing outcomes, see the deadline hook (the subscription's requested-deadline-missed callback).
```

[RCLLF-H001](../reference/diagnostic-codes.md#rcllf-h001) says that these topics use
best-effort QoS. DDS may drop a message on such a topic, and rcllf then reports the
message as missing.

### Compare the stops

Each run prints one line when the vehicle stands still. It then keeps running until
you stop it with Ctrl-C:

```text
BF_STOP position=<m> step=<ms>
```

Three stock runs gave three positions:

```text
BF_STOP position=35.459722000004575 step=3715
BF_STOP position=35.428510080004621 step=3727
BF_STOP position=35.542836000004669 step=3770
```

Every run under rcllf gives the same line:

```text
BF_STOP position=35.369890000004609 step=3742
```

### When the run under rcllf ends early { #when-the-run-ends-early }

The generated program checks that it keeps up with the wall clock. When it falls more
than 200 ms behind, it logs
[`worker_lag_exceeded`](../guides/troubleshooting.md#worker-lag-exceeded) and ends
with exit code 3. Leave such a run out of the comparison and run again.

## Next

- [Run rcllf on your workspace](../guides/run-on-your-workspace.md) takes a package or
  a workspace of yours through the steps.
- [Simulate a plant](../guides/simulation.md) describes how a simulator runs inside
  the generated program.
- The [Support Matrix](../guarantees/support-matrix.md) lists every feature.
