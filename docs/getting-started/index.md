# Quickstart

This page runs one example twice, as plain ROS 2 and under rcllf, and then a second
example in which the two runs differ.

## Requirements { #supported-setup }

| | |
|---|---|
| Platform | x86_64 Linux |
| Tools | Git, [Docker](https://docs.docker.com/get-docker/) 20.10 or later and [Docker Compose](https://docs.docker.com/compose/install/) v2 or later |
| Memory | About 8 GB free |

[Installation and Platforms](installation.md) covers other platforms. The
[Support Matrix](../features/support-matrix.md) lists which ROS 2 features rcllf supports.

## 1. Start the container

```bash
git clone --branch v0.1.3 https://github.com/CPS-RWTH/rcllf.git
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

```bash
cd packages && source install/setup.bash
```

### Pull the image instead of building it { #the-source-and-the-image }

The release also publishes the image. Pull the one that matches your checkout and give it
the name Compose uses:

```bash
docker pull ghcr.io/cps-rwth/rcllf:0.1.3-deps
docker tag ghcr.io/cps-rwth/rcllf:0.1.3-deps ghcr.io/cps-rwth/rcllf:dev
```

[Installation and Platforms](installation.md#the-images) lists the images and their tags.

## 2. Run the example as plain ROS 2

`pubsub_example` has two nodes. `publisher_node` publishes a sensor reading on
`/sensor_data` every 500 ms, and `subscriber_node` logs each reading it receives.

```bash
ros2 launch pubsub_example bringup.launch.py
```

```text
[subscriber_node-2] [INFO] [1794890217.114799166] [subscriber_node]: Subscriber node started.
[publisher_node-1] [INFO] [1794890217.114888826] [publisher_node]: Publisher node started.
[publisher_node-1] [INFO] [1794890217.614995995] [publisher_node]: Publishing: temp=20.0, humidity=40.0, pressure=1013.0
[subscriber_node-2] [INFO] [1794890217.615327216] [subscriber_node]: I heard: temp=20.0, humidity=40.0, pressure=1013.0
[publisher_node-1] [INFO] [1794890218.114982784] [publisher_node]: Publishing: temp=21.0, humidity=41.0, pressure=1014.0
[subscriber_node-2] [INFO] [1794890218.115199214] [subscriber_node]: I heard: temp=21.0, humidity=41.0, pressure=1014.0
```

Each node is its own process (`publisher_node-1`, `subscriber_node-2`). DDS carries
the samples between them, and each process runs its callbacks when its executor gets
to them. Stop the run with Ctrl-C.

## 3. Run it under rcllf

```bash
colcon lf --package pubsub_example && source install/setup.bash
ros2 lf launch pubsub_example bringup
```

`colcon lf` works in four steps:

| Step | What it does |
|---|---|
| Analyze | reads the launch files and the C++ sources and records nodes, timers, topics and callbacks |
| Configure | writes the execution configuration with default values |
| Generate | writes an LF program with one reactor per node class, as a colcon package |
| Build | compiles that package with `lfc` |

Each launch file of the package becomes one generated package under
`packages/lf-generated/`. `ros2 lf launch pubsub_example bringup` starts the one
generated from `bringup.launch.py`:

```text
[Bringup-1] [INFO] [...] [ros2_lf_binding.corr]: rcllf corr: admitted edge 0 PublisherNode -> SubscriberNode on '/sensor_data' (d = 0 ns, ...
[Bringup-1] [INFO] [...] [ros2_lf_binding]: Bound subscription RID 1 (SubscriberNode::topic_callback, topic 'sensor_data', resolved '/sensor_data', take_mode=skip timeout_ms=100)
[Bringup-1] [INFO] [...] [ros2_lf_binding]: Bound timer RID 0 (PublisherNode::timer_callback, period 500000000 ns)
[Bringup-1] [INFO] [...] [publisher_node]: Publishing: temp=20.0, humidity=40.0, pressure=1013.0
[Bringup-1] [INFO] [...] [subscriber_node]: I heard: temp=20.0, humidity=40.0, pressure=1013.0
[Bringup-1] [INFO] [...] [publisher_node]: Publishing: temp=21.0, humidity=41.0, pressure=1014.0
[Bringup-1] [INFO] [...] [subscriber_node]: I heard: temp=21.0, humidity=41.0, pressure=1014.0
```

Compared with the plain ROS 2 run:

- **One process.** Both nodes run in `Bringup-1`, the generated LF program. The node
  code is the same as in step 2.
- **The LF runtime calls the callbacks.** Each `Bound` line is one callback that the
  program now triggers: the publisher's timer and the subscriber's subscription. The
  number after `RID` is the callback's
  [reaction ID](../design/glossary.md#rid-reaction-id).
- **Each publish is paired with one delivery.** The `admitted edge` line says that
  `/sensor_data` has
  [publication correspondence](../features/correspondence.md): the subscriber callback
  gets the sample published at the same
  [logical time](../design/glossary.md#logical-time), and rcllf reports a missing
  sample.

With one publisher and one subscriber, both runs print the same values. The next
example has two publishers on one topic, and there the runs differ.

## 4. Two publishers, one subscriber

`fanin_order_example` starts three nodes. `gg_pub_a` and `gg_pub_b` are two instances
of one publisher class; each publishes on `/cmd` every 20 ms. `gg_sub` subscribes to
`/cmd` and logs every delivery as a `gg_rx` line with the publisher (`pub`) and its
sequence number (`seq`).

In each of the three runs below, read the `gg_rx` lines and note the order of `a` and
`b`. Stop each run with Ctrl-C, start it a second time and compare the order again.

### Plain ROS 2

```bash
ros2 launch fanin_order_example gg.launch.py
```

```text
[gg_subscriber-3] [INFO] [1796046295.105885993] [gg_sub]: gg_rx {"i":0,"pub":"b","seq":0,"steady_ns":924580543878596}
[gg_subscriber-3] [INFO] [1796046295.106169163] [gg_sub]: gg_rx {"i":1,"pub":"a","seq":0,"steady_ns":924580544166466}
[gg_subscriber-3] [INFO] [1796046295.125879627] [gg_sub]: gg_rx {"i":2,"pub":"b","seq":1,"steady_ns":924580563872900}
[gg_subscriber-3] [INFO] [1796046295.126186457] [gg_sub]: gg_rx {"i":3,"pub":"a","seq":1,"steady_ns":924580564183680}
```

The three nodes are three processes. `gg_sub` gets the samples in the order in which
they arrive, and that order depends on when each publisher process started and on
scheduling. It can change within a run and from one run to the next.

### rcllf, one process

```bash
colcon lf --package fanin_order_example && source install/setup.bash
ros2 launch lf_generated_fanin_order_example_gg lf_gg.launch.py
```

```text
[Gg-1] [INFO] [1796046734.285604276] [gg_sub]: gg_rx {"i":0,"pub":"a","seq":0,"steady_ns":925019723601479}
[Gg-1] [INFO] [1796046734.285706846] [gg_sub]: gg_rx {"i":1,"pub":"b","seq":0,"steady_ns":925019723704599}
[Gg-1] [INFO] [1796046734.305493755] [gg_sub]: gg_rx {"i":2,"pub":"a","seq":1,"steady_ns":925019743491218}
[Gg-1] [INFO] [1796046734.305557345] [gg_sub]: gg_rx {"i":3,"pub":"b","seq":1,"steady_ns":925019743555178}
```

rcllf treats the two connections into `gg_sub` as one fan-in group with a single
delivery order. The order is fixed when the program is generated: samples are sorted
by logical time, and two samples with the same logical time by a fixed rank of their
publishers. Every run delivers the same sequence.
[Several publishers into one subscription](../features/correspondence.md#several-publishers-into-one-subscription)
gives the full rule.

### rcllf, one process per node

`--federate per-node` generates one LF program per node, called a
[federate](../design/glossary.md#federate-federation). The generated launch file
starts the three federates and the
[RTI](../design/glossary.md#rti-run-time-infrastructure), the LF process that
coordinates logical time between them.

```bash
colcon lf-analyze --package fanin_order_example --launch-file gg.launch.py
colcon lf-generate --package fanin_order_example --federate per-node
colcon lf-build --package fanin_order_example && source install/setup.bash
ros2 launch lf_generated_fanin_order_example_gg_federated lf_gg_federated.launch.py
```

```text
[federate__gg_sub-4] [INFO] [1796046794.881708597] [gg_sub]: gg_rx {"i":0,"pub":"a","seq":0,"steady_ns":925080319705670}
[federate__gg_sub-4] [INFO] [1796046794.881916467] [gg_sub]: gg_rx {"i":1,"pub":"b","seq":0,"steady_ns":925080319914070}
[federate__gg_sub-4] [INFO] [1796046794.901136705] [gg_sub]: gg_rx {"i":2,"pub":"a","seq":1,"steady_ns":925080339134298}
[federate__gg_sub-4] [INFO] [1796046794.901199235] [gg_sub]: gg_rx {"i":3,"pub":"b","seq":1,"steady_ns":925080339197128}
```

The process layout is that of the plain ROS 2 run: one process per node, with the
samples sent over DDS. The delivery order is that of the one-process rcllf run,
because the publisher ranks are fixed before the program is split.
[Federation](../features/federation.md) describes the other ways to split a system.

## Next steps

- [Your First LF Run](first-lf-run.md) repeats step 3 one command at a time and opens
  the files each step writes.
- [How rcllf Works](how-rcllf-works.md) explains the LF concepts and the pipeline on
  one page. The [Glossary](../design/glossary.md) defines the terms.
- [Bring Your Own ROS 2 Code](../guides/bring-your-own-code.md) converts your own
  package.
- [Example Packages](../examples/index.md) lists examples for services, actions,
  lifecycle nodes and more.
- [Troubleshooting](../reference/troubleshooting.md) lists error messages by symptom.
