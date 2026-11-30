# Your First LF Run

This page converts `pubsub_example` from the [Quickstart](index.md) one command at a
time and opens the files each step writes. Run the commands in the dev container. In
the excerpts, `...` marks lines that were cut.

## 1. Source the workspace

The dev container built the runtime and the example packages when it started. All
commands below run from `packages/`, the colcon workspace:

```bash
cd packages
source install/setup.bash
```

## 2. Analyze

```bash
colcon lf-analyze --package pubsub_example
```

The analyzer prints nothing for about half a minute while it reads the sources, then:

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
`src/subscriber_node.cpp`. `after_delay_ns` is `null`: no logical delay is set for this
connection, so it gets none (see step 3).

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
    "offset_ms": 0.0,
    "callback_expr": null
  }
],
```

`period_ms: 500.0` is the `500ms` argument of the
`this->create_wall_timer(500ms, ...)` call in `PublisherNode`'s constructor, and
`callback: "timer_callback"` is the method bound to it. The timer is in
`default_group` because the node creates no callback group of its own.
[Reference: Data Model](../reference/data-model.md) documents every field.

## 3. Generate

```bash
colcon lf-generate --system-json lf-analysis/pubsub_example/bringup/system.json
```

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

The last entry is a colcon package named `lf_generated_<package>_<system>`. `<system>`
is the launch file stem with the underscores removed, in lower case:
`bringup.launch.py` gives `bringup`. The directories under `packages/lf-generated/`
show the exact names; see
[Generated package names](../reference/cli.md#generated-package-names).

The package holds a copy of the program,
`lf-generated/lf_generated_pubsub_example_bringup/lf/Bringup.lf` (the same file as
`lf-analysis/pubsub_example/bringup/lf/Bringup.lf`). In LF, a *reactor* is a
component, the counterpart of a node. A *reaction* is a block of code that the runtime
triggers, the counterpart of a callback.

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
    timer t_timer_callback(0, 500 msec)
    physical action ingress_wake
    logical action ingress_drain

    reaction(t_timer_callback) rcllf_bound -> corr_e0 {=
        ros2_lf_invoke_timer(self, RID_PublisherNode_timer_callback);
        { uint32_t n = ros2_lf_corr_emit(self, 0); if (n > 0) { rcllf_corr_t c = {0, n}; lf_set(corr_e0, c); } }
    =}
    ...
}
```

- **The timer.** The 500 ms period from `system.json` is now the LF timer
  `timer t_timer_callback(0, 500 msec)`.
- **Two nested reactors.** The node became one reactor per callback group: the outer
  `PublisherNode` and an inner `PublisherNode_DefaultGroup` that holds the callbacks
  of that group.
- **The reaction calls your callback.** `ros2_lf_invoke_timer` calls the compiled
  `PublisherNode::timer_callback`, so the code that runs is the C++ in the node
  source. After the call, `ros2_lf_corr_emit` counts what the callback published on
  the topic and sends that count on the output port `corr_e0`. The subscriber's side
  uses it to know which messages belong to this reaction.
- **The ingress actions.** `ingress_wake` and `ingress_drain` (their reactions are cut
  from the excerpt) take in work that arrives from outside the program, such as a
  service response. This example has none.

### The reaction IDs

`RID_PublisherNode_timer_callback` identifies the callback that the reaction invokes.
`lf/include/ros2_lf_reaction_ids.h` defines one ID per callback in the system:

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

This connection decides the order of the two callbacks, in place of the DDS topic. The
message itself still travels through ROS 2. The connection carries the count from
`corr_e0`, and the subscriber's reaction delivers the matching messages to
`topic_callback`.

The connection has no `after` clause, so the subscriber's reaction runs at the same
[*logical time*](../design/glossary.md#logical-time) as the publisher's. Logical time
is LF's model of when things happen, which the runtime advances independently of the
wall clock. LF runs the subscriber's reaction after the publisher's because one reads
the port the other writes. The delivery to `topic_callback` goes through a zero-delay
logical action, so it runs one [microstep](../design/glossary.md#microstep) later,
still at the same logical time.

No delay is the default: neither `after_delay_ns` in `system.json` (`null`, see
step 2) nor a `--after-delay` flag set one.
[The `after`-delay contract](../design/time-and-coordination.md#why-after-delays-are-a-let-style-contract-not-a-latency-measurement)
says what a delay means, and the
[CLI Reference](../reference/cli.md#colcon-lf-generate) how to set one.

## 4. Build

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

Both nodes are in that one binary, scheduled by the LF runtime. `lfc` prints its
`info:` progress lines on stderr, so the build summary ends with
`1 package had stderr output: lf_generated_pubsub_example_bringup`.

## 5. Run

```bash
ros2 lf launch pubsub_example bringup
```

`ros2 lf launch` resolves to the launch file that step 4 installed. The direct command
is:

```bash
ros2 launch lf_generated_pubsub_example_bringup lf_bringup.launch.py
```

```text
[Bringup-1] [INFO] [1794837917.694428418] [lf_component_manager]: Found 2 non-component node(s) in registry
[Bringup-1] [INFO] [1794837917.694450858] [lf_component_manager]: Registered non-component node: PublisherNode
[Bringup-1] [INFO] [1794837917.694461978] [lf_component_manager]: Registered non-component node: SubscriberNode
...
[Bringup-1] [INFO] [1794837917.697163647] [lf_component_manager]: ros2_lf_runtime_wait_ready: all subscriptions matched; LF start time anchored
[Bringup-1] [INFO] [1794837917.697982296] [ros2_lf_binding]: Bound subscription RID 1 (SubscriberNode::topic_callback, topic 'sensor_data', resolved '/sensor_data', take_mode=skip timeout_ms=100)
[Bringup-1] [INFO] [1794837917.697997026] [ros2_lf_binding]: Bound timer RID 0 (PublisherNode::timer_callback, period 500000000 ns)
...
[Bringup-1] [INFO] [1794837917.698272656] [publisher_node]: Publishing: temp=20.0, humidity=40.0, pressure=1013.0
[Bringup-1] [INFO] [1794837917.699085036] [subscriber_node]: I heard: temp=20.0, humidity=40.0, pressure=1013.0
...
[Bringup-1] [INFO] [1794837918.197757790] [publisher_node]: Publishing: temp=21.0, humidity=41.0, pressure=1014.0
[Bringup-1] [INFO] [1794837918.198174430] [subscriber_node]: I heard: temp=21.0, humidity=41.0, pressure=1014.0
```

- **The `Bound` lines.** `Bound timer RID 0` says that `PublisherNode::timer_callback`
  runs from the LF timer of step 3, not from the ROS 2 executor. The callback is
  unchanged; the LF runtime decides when it runs. RID 0 and RID 1 are the IDs from the
  header in step 3, each printed with its callback.
- **The pairing.** The log lines are those of the `RCLCPP_INFO` calls in the node
  sources. Every `Publishing` is followed by the matching `I heard` at the same logical
  time, because the connection from step 3 orders the subscriber's reaction after the
  publisher's. Under a stock executor that order depends on thread scheduling and DDS
  delivery.

Stop the run with Ctrl-C. The LF runtime then prints the events left on its queue and
the elapsed logical time:

```text
[Bringup-1] WARNING: ---- There are 1 unprocessed future events on the event queue.
[Bringup-1] WARNING: ---- The first future event has timestamp (5500000000, 0) after start tag.
[Bringup-1] WARNING: ---- Cleared 1 unprocessed events from the event queue.
[Bringup-1] ---- Elapsed logical time (in nsec): 5,000,000,000
```

The future event is the next timer firing.

### Check a saved log

```bash
python3 scripts/check_tutorial_output.py <log>
```

Run from the checkout, the script checks that each publication is heard once, with the
same values, in order. It prints one summary line such as
`published 39 (k=0..38), heard 39, values 20+k/40+k/1013+k, alternating` and exits 0.
On a failure it prints a `mismatch:` line and exits 1.

!!! tip "`colcon lf` runs this pipeline in one command"
    `colcon lf --package pubsub_example` runs analyze, configure, generate and build
    and produces the same `lf_generated_pubsub_example_bringup` package. The
    configure step writes a default `config/execution.yaml` next to each analysis, and
    `colcon lf-generate` reads it when it is there (after the Quickstart it is). The
    default file sets nothing, so the program is the same with or without it. Start it with
    `ros2 lf launch pubsub_example bringup`. See
    [CLI Reference](../reference/cli.md#colcon-lf-all-in-one).

## Next steps

- [How rcllf Works](how-rcllf-works.md) has the whole pipeline on one page.
- [Example Packages](../examples/index.md) runs the same pipeline on services,
  actions, lifecycle nodes and composed components.
- [Design: Architecture](../design/architecture.md) describes how the analyzer and the
  generator produce these files.
- [Bring Your Own Code](../guides/bring-your-own-code.md) converts your own ROS 2
  package the same way.
- [Porting Guide](../guides/porting-guide.md) says what to change when the analyzer
  cannot read a node.
