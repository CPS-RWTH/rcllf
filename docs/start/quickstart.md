# Quickstart

<!-- doccheck page cwd=/workspace -->

Run one example twice, as stock ROS 2 and under rcllf, and compare the two logs. You
need x86_64 Linux with Git, Docker and Docker Compose;
[Install](install.md#requirements) has the full requirements and the other platforms.

## 1. Start the container

<!-- doccheck skip reason=host -->

```bash
git clone --branch v0.2.3 https://github.com/CPS-RWTH/rcllf.git
cd rcllf
git submodule update --init third_party/reactor-c
docker compose build dev
docker compose run --rm dev
```

The last command builds the rcllf runtime and the example packages, then opens a shell
in `/workspace`, which is your checkout. The image build and the first start take a few
minutes each. To skip the image build,
[pull the image](install.md#pulling-pre-built-images).

All commands below run in that shell, from the colcon workspace:

<!-- doccheck run -->

```bash
cd packages && source install/setup.bash
```

## 2. Run the example as stock ROS 2

Stock ROS 2 means the nodes started with `ros2 launch` and the normal ROS 2 executor,
without rcllf. `pubsub_example` has two nodes. `publisher_node` publishes a sensor
reading on `/sensor_data` every 500 ms, and `subscriber_node` logs each reading it
receives.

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

`colcon lf` reads the launch files and the C++ sources of the package, generates one
Lingua Franca (LF) program per launch file and builds it.
`ros2 lf launch pubsub_example bringup` starts the program generated from
`bringup.launch.py`:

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
  program now triggers. `RID` is the number rcllf gives each callback.
- **Each publish is paired with one delivery.** The `admitted edge` line says that
  rcllf delivers to `SubscriberNode` exactly the message of each publish of
  `PublisherNode` on `/sensor_data`. This is
  [publication correspondence](../guarantees/delivery.md).
- **The settings are at their defaults.** `d = 0 ns` says that the subscriber's
  callback runs at the same logical time as the publisher's callback.
  `take_mode=skip timeout_ms=100` says that the subscription waits up to 100 ms for
  a message that was published and has not arrived yet. Both are
  [settings](../guides/configure-execution.md) in `execution.yaml`.

Stop the run with Ctrl-C.

## Next

With one publisher and one subscriber, both runs print the same values.

- [Two publishers, one subscriber](how-it-works.md#two-publishers-one-subscriber) runs
  a system in which stock ROS 2 and rcllf deliver in a different order.
- [Your First LF Run](../tutorials/first-run.md) runs the steps of `colcon lf` one at a
  time and opens the files each step writes.
