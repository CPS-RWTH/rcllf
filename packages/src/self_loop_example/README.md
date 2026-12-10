# self_loop_example

A node that subscribes to the topic it publishes.

## Pattern

**Node:** `SelfLoopNode` (extends `rclcpp::Node`)

| Element | Type | Detail |
|---------|------|--------|
| Timer | `create_wall_timer` | Period 100 ms, publishes the next counter value |
| Publisher | `std_msgs/Int32` | Topic `self_count`, values 0 to 19, then silent |
| Subscription | `std_msgs/Int32` | Topic `self_count`, logs every received value |

Under rcllf the self edge goes through publication correspondence. It
has no LF connection. The timer reaction hands its publish record to the
correspondence carrier and schedules the subscription's drain action, which
dispatches each value once, in order, at the publish time plus the default topic
delay. The closing `rcllf corr:` line shows `"MATCHED":20`. If the subscription
sat in another callback group than the timer, the edge would stay a stub link with
the reason `self_loop_split`. Any other admission refusal, for example
`burst_unbounded` when the analyzer found no publish bounds, also keeps the stub link.

## Overload variant

`SelfLoopOverloadNode` (launch `overload`) runs the self loop under CPU overload. A 10 ms timer publishes 0 to 19 on `self_overload`, BEST_EFFORT, and the
callback spends 15 ms of CPU per message on a depth-2 reader.
`scripts/run_overload.sh <stock|rcllf> <runs> <seconds> <out_dir>` runs it
repeatedly and checks each run against 0 to 19 in order. `PIN_CPU=<n>` pins the
run to one CPU and `HOGS=<k>` adds busy loops on that CPU. Run it inside the dev
container from the repository root (`ros2 lf launch` finds the generated system
from there) after `LF_LAUNCH=overload docker/lf_build.sh self_loop_example`:

```bash
packages/src/self_loop_example/scripts/run_overload.sh rcllf 10 15 /tmp/overload
```

The Fast DDS profile `config/fastdds_no_intraprocess.xml` turns off intraprocess
delivery, for `stock` runs only:

```bash
FASTDDS_DEFAULT_PROFILES_FILE=packages/src/self_loop_example/config/fastdds_no_intraprocess.xml \
  packages/src/self_loop_example/scripts/run_overload.sh stock 10 15 /tmp/overload
```

rcllf refuses to start an admitted correspondence edge while a Fast DDS XML profile
is set (check `xml_profile`). With the profile, an `rcllf` run exits 1 at
startup before any value.

## Run

Inside the dev container, from `packages/`:

```bash
ros2 launch self_loop_example bringup.launch.py        # stock ROS 2
colcon lf --package self_loop_example
source install/setup.bash
ros2 lf launch self_loop_example bringup               # under rcllf
```

## What to Expect

```
[INFO] [self_loop_node]: Received: 0
[INFO] [self_loop_node]: Received: 1
...
[INFO] [self_loop_node]: Received: 19
```

The node then stops publishing and the launch keeps running until Ctrl-C. Under rcllf the
shutdown prints one reconcile line for the self-loop edge with `"MATCHED":20`.
