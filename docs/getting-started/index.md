# Quickstart

<!-- doccheck page cwd=/workspace -->

Run one example twice, as stock ROS 2 and under rcllf, and then a second example in
which the two runs differ. At the end you have a working dev container and know the two
commands that run a package under rcllf.

## Requirements { #supported-setup }

| | |
|---|---|
| Platform | x86_64 Linux. [Installation and Platforms](installation.md) gives the status of arm64, macOS and Windows. |
| Tools | Git, [Docker](https://docs.docker.com/get-docker/) 20.10 or later and [Docker Compose](https://docs.docker.com/compose/install/) v2 or later |
| Memory | About 8 GB free |

## 1. Start the container

<!-- doccheck skip reason=host -->

```bash
git clone --branch v0.2.0 https://github.com/CPS-RWTH/rcllf.git
cd rcllf
git submodule update --init third_party/reactor-c
docker compose build dev
docker compose run --rm dev
```

The image holds ROS 2 Jazzy, the Lingua Franca compiler `lfc` and the rcllf tools. The
last command builds the rcllf runtime and the example packages, then opens a shell in
`/workspace`, which is your checkout. The image build and the first start take a few
minutes each.

All commands below run in that shell, from the colcon workspace:

<!-- doccheck run -->

```bash
cd packages && source install/setup.bash
```

### Pull the image instead of building it { #the-source-and-the-image }

The release also publishes the image. Instead of `docker compose build dev`, pull it
and give it the name Compose uses with the two commands under
[The images](installation.md#the-images).

## 2. Run the example as stock ROS 2

Stock ROS 2 means the nodes started with `ros2 launch` and the normal ROS 2 executor,
without rcllf. `pubsub_example` has two nodes. `publisher_node` publishes a sensor reading on
`/sensor_data` every 500 ms, and `subscriber_node` logs each reading it receives.

<!-- doccheck run stop=6 -->

```bash
ros2 launch pubsub_example bringup.launch.py
```

<!-- doccheck expect -->

```text
[subscriber_node-2] [INFO] [1794890217.114799166] [subscriber_node]: Subscriber node started.
[publisher_node-1] [INFO] [1794890217.114888826] [publisher_node]: Publisher node started.
[publisher_node-1] [INFO] [1794890217.614995995] [publisher_node]: Publishing: temp=20.0, humidity=40.0, pressure=1013.0
[subscriber_node-2] [INFO] [1794890217.615327216] [subscriber_node]: I heard: temp=20.0, humidity=40.0, pressure=1013.0
[publisher_node-1] [INFO] [1794890218.114982784] [publisher_node]: Publishing: temp=21.0, humidity=41.0, pressure=1014.0
[subscriber_node-2] [INFO] [1794890218.115199214] [subscriber_node]: I heard: temp=21.0, humidity=41.0, pressure=1014.0
```

Each node is its own process (`publisher_node-1`, `subscriber_node-2`). DDS carries
the messages between them, and each process runs its callbacks when its executor gets
to them. Stop the run with Ctrl-C.

## 3. Run it under rcllf

<!-- doccheck run stop=8 -->

```bash
colcon lf --package pubsub_example && source install/setup.bash
ros2 lf launch pubsub_example bringup
```

`colcon lf` works in four steps:

| Step | What it does |
|---|---|
| Analyze | reads the launch files and the C++ sources and records nodes, timers, topics and callbacks |
| Configure | writes `execution.yaml`, the settings file of the generated program; as written it sets nothing, so the defaults apply |
| Generate | writes an LF program that calls your callbacks, as a colcon package |
| Build | compiles that package and your node sources into one executable |

Each launch file of the package becomes one generated package under
`packages/lf-generated/`. `ros2 lf launch pubsub_example bringup` starts the one
generated from `bringup.launch.py`:

<!-- doccheck expect anyorder=2-3 -->

```text
[Bringup-1] [INFO] [...] [ros2_lf_binding.corr]: rcllf corr: admitted edge 0 PublisherNode -> SubscriberNode on '/sensor_data' (d = 0 ns, ...
[Bringup-1] [INFO] [...] [ros2_lf_binding]: Bound subscription RID 1 (SubscriberNode::topic_callback, topic 'sensor_data', resolved '/sensor_data', take_mode=skip timeout_ms=100)
[Bringup-1] [INFO] [...] [ros2_lf_binding]: Bound timer RID 0 (PublisherNode::timer_callback, period 500000000 ns)
[Bringup-1] [INFO] [...] [publisher_node]: Publishing: temp=20.0, humidity=40.0, pressure=1013.0
[Bringup-1] [INFO] [...] [subscriber_node]: I heard: temp=20.0, humidity=40.0, pressure=1013.0
[Bringup-1] [INFO] [...] [publisher_node]: Publishing: temp=21.0, humidity=41.0, pressure=1014.0
[Bringup-1] [INFO] [...] [subscriber_node]: I heard: temp=21.0, humidity=41.0, pressure=1014.0
```

Compared with the stock ROS 2 run:

- **One process.** Both nodes run in `Bringup-1`, the generated program. The node
  code is the same as in step 2.
- **The LF runtime calls the callbacks.** Each `Bound` line is one callback that the
  program now triggers. Here these are the publisher's timer callback and the
  subscriber's subscription callback. `RID` is the number rcllf gives each callback.
- **Each publish is paired with one delivery.** An *edge* is one
  publisher-to-subscriber connection on a topic. On an *admitted edge*, rcllf
  delivers to the subscriber exactly the message that each publish produced. rcllf
  calls this [publication correspondence](../features/correspondence.md). An edge is
  admitted when both of these hold: the publish comes from a timer or subscription
  callback, and rcllf knows a bound on how many messages that callback publishes. The
  `admitted edge` line says that the edge from `PublisherNode` to `SubscriberNode` on
  `/sensor_data` is admitted. If a message does not arrive in time, the log reports
  it.
- **The settings are at their defaults.** `d = 0 ns` says that the subscriber's
  callback runs at the same logical time as the publisher's callback.
  `take_mode=skip timeout_ms=100` says that the subscription waits up to 100 ms for
  a message that was published and has not arrived yet. Both values are
  [settings](../guides/configure-execution.md) that you can change in
  `execution.yaml`.

With one publisher and one subscriber, both runs print the same values. The next
example has two publishers on one topic, and there the runs differ.

## 4. Two publishers, one subscriber

`fanin_order_example` starts three nodes. `gg_pub_a` and `gg_pub_b` are two instances
of one publisher class; each publishes on `/cmd` every 20 ms. `gg_sub` subscribes to
`/cmd` and logs every delivery as a `gg_rx` line with the publisher (`pub`) and its
sequence number (`seq`).

Each of the three runs below prints `gg_rx` lines. Compare the order of `a` and `b`.
Stop each run with Ctrl-C.

### Stock ROS 2

<!-- doccheck run stop=3 -->

```bash
ros2 launch fanin_order_example gg.launch.py
```

<!-- doccheck expect mask=fanin-order -->

```text
[gg_subscriber-3] [INFO] [1796046295.105885993] [gg_sub]: gg_rx {"i":0,"pub":"b","seq":0,"steady_ns":924580543878596}
[gg_subscriber-3] [INFO] [1796046295.106169163] [gg_sub]: gg_rx {"i":1,"pub":"a","seq":0,"steady_ns":924580544166466}
[gg_subscriber-3] [INFO] [1796046295.125879627] [gg_sub]: gg_rx {"i":2,"pub":"b","seq":1,"steady_ns":924580563872900}
[gg_subscriber-3] [INFO] [1796046295.126186457] [gg_sub]: gg_rx {"i":3,"pub":"a","seq":1,"steady_ns":924580564183680}
```

The three nodes are three processes. `gg_sub` gets the messages in the order in which
they arrive, and that order depends on when each publisher process started and on
scheduling. This run delivered `b` before `a`. Another run can deliver `a` before `b`,
and the order can change within a run.

### rcllf, one process

<!-- doccheck run stop=3 -->

```bash
colcon lf --package fanin_order_example && source install/setup.bash
ros2 launch lf_generated_fanin_order_example_gg lf_gg.launch.py
```

<!-- doccheck expect -->

```text
[Gg-1] [INFO] [1796046734.285604276] [gg_sub]: gg_rx {"i":0,"pub":"a","seq":0,"steady_ns":925019723601479}
[Gg-1] [INFO] [1796046734.285706846] [gg_sub]: gg_rx {"i":1,"pub":"b","seq":0,"steady_ns":925019723704599}
[Gg-1] [INFO] [1796046734.305493755] [gg_sub]: gg_rx {"i":2,"pub":"a","seq":1,"steady_ns":925019743491218}
[Gg-1] [INFO] [1796046734.305557345] [gg_sub]: gg_rx {"i":3,"pub":"b","seq":1,"steady_ns":925019743555178}
```

The two edges into `gg_sub` are admitted. Several admitted edges into one subscription
form a *fan-in group*, and rcllf delivers their messages in
[one fixed order](../features/correspondence.md#several-publishers-into-one-subscription).
Messages are sorted by logical time. Two messages with the same logical time are sorted
by the *rank* of their publisher, which is its alphabetical position. `gg_pub_a` comes
before `gg_pub_b`, so every run delivers `a` before `b`.

### rcllf, one process per node

A system can also run as several processes. Each process is then one LF program,
called a *federate*. `--federate per-node` generates one federate per node;
[other groupings](../features/federation.md#choose-how-nodes-are-grouped) put several
nodes into one federate. The generated launch file starts the three federates and the *RTI*, the LF process that
coordinates logical time between them.

The three commands below are the Analyze, Generate and Build steps of `colcon lf`, run
one at a time. `--federate` is an option of the Generate step.

<!-- doccheck run stop=6 -->

```bash
colcon lf-analyze --package fanin_order_example --launch-file gg.launch.py
colcon lf-generate --package fanin_order_example --federate per-node
colcon lf-build --package fanin_order_example && source install/setup.bash
ros2 launch lf_generated_fanin_order_example_gg_federated lf_gg_federated.launch.py
```

<!-- doccheck expect -->

```text
[federate__gg_sub-4] [INFO] [1796046794.881708597] [gg_sub]: gg_rx {"i":0,"pub":"a","seq":0,"steady_ns":925080319705670}
[federate__gg_sub-4] [INFO] [1796046794.881916467] [gg_sub]: gg_rx {"i":1,"pub":"b","seq":0,"steady_ns":925080319914070}
[federate__gg_sub-4] [INFO] [1796046794.901136705] [gg_sub]: gg_rx {"i":2,"pub":"a","seq":1,"steady_ns":925080339134298}
[federate__gg_sub-4] [INFO] [1796046794.901199235] [gg_sub]: gg_rx {"i":3,"pub":"b","seq":1,"steady_ns":925080339197128}
```

The process layout is that of the stock ROS 2 run: one process per node, with the
messages sent over DDS. The delivery order is that of the run in one process
under rcllf, because the ranks are fixed before the program is split.

## Next

[Your First LF Run](first-lf-run.md) runs the steps of `colcon lf` one at a time and
opens the files each step writes.
