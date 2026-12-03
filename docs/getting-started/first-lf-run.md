# Your First LF Run

<!-- doccheck page cwd=/workspace -->

`colcon lf` runs four steps: Analyze, Configure, Generate and Build. Run them one at a
time on `pubsub_example`, the package with one publisher node and one subscriber node,
then run the result. After each step, open the files it wrote and see which parts came
from the node source. Afterwards you can read a generated LF program and the log of its
run.

Run the commands in the dev container. In the excerpts, `...` marks lines that were
cut.

## 1. Source the workspace

The dev container built the runtime and the example packages when it started. All
commands below run from `packages/`, the colcon workspace:

<!-- doccheck run -->

```bash
cd packages
source install/setup.bash
```

## 2. Analyze

<!-- doccheck run -->

```bash
colcon lf-analyze --package pubsub_example
```

The analyzer prints nothing for about half a minute while it reads the sources, then:

<!-- doccheck expect -->

```text
==> Found 4 launch file(s) to analyze

--- pubsub_example/bringup.launch.py ---
  2 nodes, 1 topics, 0 services, 0 actions
  -> /workspace/packages/lf-analysis/pubsub_example/bringup/
...
==> All 4 launch file(s) analyzed successfully
```

The analyzer expands each of the package's four launch files, including the launch
files that `bringup.launch.py` includes, and parses the C++ of every node it finds.
Each launch file gets its own output directory. `bringup/` holds both nodes.

The topic that connects them is in `lf-analysis/pubsub_example/bringup/system.json`:

```json
"communication": {
  "topics": [
    {
      "topic": "/sensor_data",
      "message_type": "custom_interfaces::msg::SensorData",
      "publishers": [
        "publisher_node"
      ],
      "subscribers": [
        "subscriber_node"
      ],
      ...
      "after_delay_ns": null
    }
  ],
  "services": [],
  "actions": []
}
```

The topic name, the message type and both endpoints come from the `create_publisher`
and `create_subscription` calls in `src/publisher_node.cpp` and
`src/subscriber_node.cpp`.

The node entry `nodes.publisher_node` in the same file records the timer:

```json
"timers": [
  {
    "period_ms": 500.0,
    "callback": "timer_callback",
    "callback_group": "default_group",
    "member_variable": "timer_",
    "created_in": "constructor",
    "destroyed_in": null,
    "offset_ms": 500.0,
    "callback_expr": null
  }
],
```

`period_ms: 500.0` is the `500ms` argument of the
`this->create_wall_timer(500ms, ...)` call in `PublisherNode`'s constructor, and
`callback: "timer_callback"` is the method bound to it. `offset_ms: 500.0` is the time
of the first tick: one period after the start, as under stock ROS 2. The timer is in
`default_group` because the node creates no callback group of its own. The
[`system.json` reference](../reference/data-model.md) documents every field.

## 3. Configure

<!-- doccheck run -->

```bash
colcon lf-configure --package pubsub_example
```

<!-- doccheck expect -->

```text
==> package 'pubsub_example': 4 analyses [bringup, long_names, publisher_node, subscriber_node]
--- /workspace/packages/lf-analysis/pubsub_example/bringup/system.json ---
  -> /workspace/packages/lf-analysis/pubsub_example/bringup/config/execution.yaml (created)
  -> /workspace/packages/lf-analysis/pubsub_example/bringup/config/execution.reference.yaml
...
```

The step writes two files into a `config/` directory next to the `system.json` of each
of the four launch files:

- `execution.yaml` is the [settings file](../guides/configure-execution.md) of the
  generated program, the file you edit. As written it holds a `schema_version` and
  empty blocks, so every setting has its default value.
- `execution.reference.yaml` lists every setting with its default value and what it
  does, and every node and subscription of the system. No tool reads it; you copy keys
  from it into `execution.yaml`.

<a id="3-generate"></a>

## 4. Generate

<!-- doccheck run -->

```bash
colcon lf-generate --system-json lf-analysis/pubsub_example/bringup/system.json
```

<!-- doccheck expect -->

```text
==> Found 1 system(s) to generate

--- lf-analysis/pubsub_example/bringup/system.json ---
  2 nodes, 1 topics
  -> lf-analysis/pubsub_example/bringup/exec_config.json
  -> lf-analysis/pubsub_example/bringup/resolved_model.json (claim_status=supported)
  -> lf-analysis/pubsub_example/bringup/lf/Bringup.lf
  -> lf-analysis/pubsub_example/bringup/lf/include/ros2_lf_reaction_ids.h
  -> lf-generated/lf_generated_pubsub_example_bringup/src/ros2_lf_reaction_ids_init.cpp
  -> lf-analysis/pubsub_example/bringup/rcllf_trace_manifest.json (sha256 ...)
  -> lf-generated/lf_generated_pubsub_example_bringup/ (lfc package)

==> All 1 system(s) generated successfully
```

Three of these files show how your nodes became an LF program: the program
`Bringup.lf`, the header `ros2_lf_reaction_ids.h` and the generated package. Three
more hold data about the program:

- `exec_config.json` holds the settings from `execution.yaml` that the program reads at
  run time, with the default values filled in.
- [`resolved_model.json`](../reference/resolved-model.md) records every value the
  program runs with and where each value came from.
- `rcllf_trace_manifest.json` lists the events a trace of this program can contain.

The last entry is the generated colcon package,
`lf_generated_pubsub_example_bringup`. Its name is built from the package and the
launch file by the
[rule for generated package names](../reference/cli.md#generated-package-names). The
package holds a copy of the program,
`lf-generated/lf_generated_pubsub_example_bringup/lf/Bringup.lf`, identical to
`lf-analysis/pubsub_example/bringup/lf/Bringup.lf`.

The program is built from reactors, reactions, ports and connections:

- A *reactor* is an LF component, the counterpart of a node.
- A *reaction* is a block of code that the LF runtime runs when its trigger fires, the
  counterpart of a callback.
- A reactor sends values on an output *port*.
- A *connection* carries those values to an input port of another reactor.

### The publisher node

The node in `pubsub_example/src/publisher_node.cpp` (the launch file renames the node
`publisher` to `publisher_node`, the name in the logs):

```cpp
PublisherNode::PublisherNode(const rclcpp::NodeOptions & options)
: Node("publisher", options), count_(0)
{
  publisher_ = this->create_publisher<custom_interfaces::msg::SensorData>("sensor_data", 10);
  timer_ = this->create_wall_timer(500ms, std::bind(&PublisherNode::timer_callback, this));
  ...
}

void PublisherNode::timer_callback()
{
  auto message = custom_interfaces::msg::SensorData();
  ...
  ++count_;
  ...
  publisher_->publish(message);
}
```

The reactors generated from it:

```lf
reactor PublisherNode {
    output corr_e0: rcllf_corr_t
    default_group = new PublisherNode_DefaultGroup()
    default_group.corr_e0 -> corr_e0

    reaction(startup) -> default_group.rcllf_bound {=
        ros2_lf_bind_node(self, "PublisherNode");
        lf_set(default_group.rcllf_bound, 1);
    =}
}

reactor PublisherNode_DefaultGroup {
    output corr_e0: rcllf_corr_t
    input rcllf_bound: stub_t
    timer t_timer_callback(500 msec, 500 msec)
    physical action ingress_wake
    logical action ingress_drain

    reaction(t_timer_callback) rcllf_bound -> corr_e0 {=
        ros2_lf_invoke_timer(self, RID_PublisherNode_timer_callback);
        { uint32_t n = ros2_lf_corr_emit(self, 0); if (n > 0) { rcllf_corr_t c = {0, n}; lf_set(corr_e0, c); } }
    =}
    ...
}
```

- **Two nested reactors.** The node became an outer reactor `PublisherNode` and one
  inner reactor per callback group. `PublisherNode_DefaultGroup` holds the callbacks of
  `default_group`.
- **The startup reaction.** The *binding* is the rcllf library (`ros2_lf_binding`)
  through which LF reactions call your callbacks. Every function whose name starts with
  `ros2_lf_` belongs to it. At startup, `ros2_lf_bind_node` connects the reactor to the
  node object that your constructor created. Then the reaction sets the port
  `rcllf_bound`. The inner reactor's reactions read that port, so LF runs them after the
  startup reaction. The port type `stub_t` is a plain number.
- **The timer.** The timer from `system.json` is now the LF timer
  `timer t_timer_callback(500 msec, 500 msec)`: first tick at 500 ms (`offset_ms`),
  then every 500 ms (`period_ms`).
- **The reaction calls your callback.** `ros2_lf_invoke_timer` calls the compiled
  `PublisherNode::timer_callback`, so the code that runs is the C++ in the node
  source. After the call, `ros2_lf_corr_emit` counts what the callback published on
  the topic and sends that count on the output port `corr_e0`. The subscriber's side
  uses it to know which messages belong to this reaction.
- **The port `corr_e0`.** The name stands for edge 0, the admitted edge on
  `/sensor_data`. Its type `rcllf_corr_t` holds the number of
  the edge and the count.
- **The two actions.** An LF *action* is an event that code schedules while the
  program runs. The binding uses `ingress_wake` and `ingress_drain` to bring a request
  from outside the program into LF, for example a parameter change from
  `ros2 param set`. The excerpt cuts their reactions.

### The reaction IDs

A *reaction ID* (RID) is the number rcllf gives each callback of the system, so that a
reaction can name the callback it calls. `RID_PublisherNode_timer_callback` in the
reaction above is such a name. `lf/include/ros2_lf_reaction_ids.h` defines one ID per
callback:

```c
#define RID_PublisherNode_timer_callback 0
#define RID_SubscriberNode_topic_callback 1
#define RID_COUNT 2
```

The two IDs are the timer callback and the subscription callback of the node sources.

### The connection

At the end of `Bringup.lf` the main reactor connects the two nodes:

```lf
main reactor Bringup {
    publisher_node = new PublisherNode()
    subscriber_node = new SubscriberNode()

    publisher_node.corr_e0 -> subscriber_node.corr_e0
}
```

ROS 2 carries the message itself over the DDS topic, and the LF connection carries
the count from `corr_e0`. The subscriber's reaction uses that count to run
`topic_callback` once for each message the publisher's reaction published, each time
with the message of that publish.

The connection decides when the subscriber runs. LF gives every event a *logical
time*, a timestamp that the program computes instead of reading it from the clock, and
reactions run in the order of their logical times. At one logical time, a reaction that
reads a port runs after the reaction that writes it. The subscriber's reaction reads
the port that the publisher's reaction writes, so it runs at the same logical time as
the publisher's reaction and after it.

A connection can also carry an
[`after` delay](../design/time-and-coordination.md#why-after-delays-are-a-let-style-contract-not-a-latency-measurement),
written as a clause such as `after 5 msec` at the end of the connection line. The delay
moves the receiving reaction to a later logical time, the sender's logical time plus
the delay. The Generate step takes a delay from `execution.yaml`, from
`after_delay_ns` in `system.json` or from its
[`--after-delay`](../reference/cli.md#colcon-lf-generate) flag. None of them sets one
for `pubsub_example`, so the subscriber's reaction runs at the publisher's logical
time.

<a id="4-build"></a>

## 5. Build

<!-- doccheck run -->

```bash
colcon build --packages-select lf_generated_pubsub_example_bringup
source install/setup.bash
```

The package's `CMakeLists.txt` runs the Lingua Franca compiler, `lfc`, over
`Bringup.lf`, compiles the node sources alongside it, and links everything
against `ros2_lf_binding`. The result is one executable named after the main reactor
and a launch file for it:

```text
install/lf_generated_pubsub_example_bringup/lib/lf_generated_pubsub_example_bringup/Bringup
install/lf_generated_pubsub_example_bringup/share/lf_generated_pubsub_example_bringup/launch/lf_bringup.launch.py
```

Both nodes are in that one binary, scheduled by the LF runtime.

<a id="5-run"></a>

## 6. Run

<!-- doccheck run stop=4 -->

```bash
ros2 lf launch pubsub_example bringup
```

`ros2 lf launch` resolves to the launch file that the Build step installed. The direct
command is:

<!-- doccheck run stop=6 -->

```bash
ros2 launch lf_generated_pubsub_example_bringup lf_bringup.launch.py
```

<!-- doccheck expect anyorder=6-7 -->

```text
[Bringup-1] [INFO] [1796131516.831805876] [lf_component_manager]: Found 2 non-component node(s) in registry
[Bringup-1] [INFO] [1796131516.831831306] [lf_component_manager]: Registered non-component node: PublisherNode
[Bringup-1] [INFO] [1796131516.831842596] [lf_component_manager]: Registered non-component node: SubscriberNode
...
[Bringup-1] [INFO] [1796131516.835148871] [lf_component_manager]: ros2_lf_runtime_wait_ready: all subscriptions matched; LF start time anchored
[Bringup-1] [INFO] [1796131516.836054660] [ros2_lf_binding]: Bound timer RID 0 (PublisherNode::timer_callback, period 500000000 ns)
[Bringup-1] [INFO] [1796131516.836060010] [ros2_lf_binding]: Bound subscription RID 1 (SubscriberNode::topic_callback, topic 'sensor_data', resolved '/sensor_data', take_mode=skip timeout_ms=100)
...
[Bringup-1] [INFO] [1796131517.336058441] [publisher_node]: Publishing: temp=20.0, humidity=40.0, pressure=1013.0
[Bringup-1] [INFO] [1796131517.337367819] [subscriber_node]: I heard: temp=20.0, humidity=40.0, pressure=1013.0
...
[Bringup-1] [INFO] [1796131517.835886313] [publisher_node]: Publishing: temp=21.0, humidity=41.0, pressure=1014.0
[Bringup-1] [INFO] [1796131517.836421382] [subscriber_node]: I heard: temp=21.0, humidity=41.0, pressure=1014.0
```

- **The `Bound` lines.** `Bound timer RID 0` says that `PublisherNode::timer_callback`
  runs from the LF timer `t_timer_callback` in `Bringup.lf`, and the LF runtime decides
  when it runs. The callback is unchanged. RID 0 and RID 1 are the IDs from
  `ros2_lf_reaction_ids.h`, each printed with its callback.
- **The pairing.** The log lines are those of the `RCLCPP_INFO` calls in the node
  sources. Every `Publishing` is followed by the matching `I heard` at the same logical
  time, because the connection in `Bringup.lf` orders the subscriber's reaction after
  the publisher's. Under a stock executor that order depends on thread scheduling and DDS
  delivery.

Stop the run with Ctrl-C. The LF runtime then prints the events left on its queue and
the elapsed logical time:

<!-- doccheck expect mask=ctrl-c-time -->

```text
[Bringup-1] WARNING: ---- There are 1 unprocessed future events on the event queue.
[Bringup-1] WARNING: ---- The first future event has timestamp (5000000000, 0) after start tag.
[Bringup-1] WARNING: ---- Cleared 1 unprocessed events from the event queue.
[Bringup-1] ---- Elapsed logical time (in nsec): 4,500,000,000
```

LF writes a logical time as a pair such as `(5000000000, 0)`. The pair is called a
*tag*. Its first number is the logical time in nanoseconds. Its second number is the
*microstep*, a counter that orders events at the same logical time. The *start tag* is
the first tag of a run, and the logs count logical time from it. The event left on the
queue here is the timer tick at 5 s after the start.

## Next

- [How rcllf Works](how-rcllf-works.md): what each step reads and writes, and what
  changes for your system at run time.
- [The Generated Program](../design/lf-generation.md) describes every part of a
  generated LF file.
