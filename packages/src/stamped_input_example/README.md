# stamped_input_example

A subscription to a topic from outside the system, whose messages enter logical
time at their `header.stamp` instead of at their arrival.

`stamped_input_node` subscribes to `/stamped_in` (`geometry_msgs/msg/PointStamped`),
a topic no node of the launch publishes. `lf/bringup.execution.yaml` declares the
topic external with `anchor: stamp`
([Anchoring a topic at `header.stamp`](../../../docs/guides/external-topics.md#anchoring-a-topic-at-headerstamp)):

| Constant | Value | Meaning |
|---|---|---|
| `delay_ns` (T) | 200 ms | a message is late when it arrives after `header.stamp + T` |
| `ingress_reserve_ns` (R) | 50 ms | time for the take and the insert, added to the tag |
| `grid_ns` (G) | 10 ms | tags are rounded up to this grid; two on-time messages in one cell collide |

An admitted message runs its callback at the tag
`start + ceil((stamp - start) + T + R, G)`, microstep 0, whenever it arrived.

## Run

Inside the dev container, from `packages/`:

```bash
colcon lf --package stamped_input_example --timeout "6 sec"   # --fast is refused for stamp anchors
source install/setup.bash
RCLLF_TRACE_CALLBACKS=1 ros2 lf launch stamped_input_example bringup
```

In a second shell, publish a message stamped now:

```bash
ros2 topic pub --once /stamped_in geometry_msgs/msg/PointStamped \
  "{header: {stamp: now, frame_id: ext}, point: {x: 1.0}}"
```

The node logs the message, and the binding's `external_arrival` trace line shows its
disposition (`admitted`, `late`, `collision`, ...) and its tag. At the end of the run the
program prints the counts per disposition.

`test/test_stamp_anchor_system.py` feeds seven messages with stamps chosen against the
start tag of the run: one in the future, one in the past but within T, a late one, two
in one grid cell, one in a cell of its own and one past the timeout. It derives each
tag by hand and compares it with the binding's `external_arrival` and `callback_start`
lines and the node's log. It skips unless the generated system is installed;
`STAMPED_INPUT_NO_SKIP=1` makes it fail instead.

## Record and replay

The `replay` launch runs `stamped_echo_node`: the same stamp-anchored `/stamped_in`
plus `/stamped_out`, which has an output deadline so that each publish is recorded
([Record and replay](../../../docs/guides/external-topics.md#record-and-replay)).

```bash
RCLLF_PLANT_RECORD=/tmp/rec ros2 lf launch stamped_input_example replay   # record a live run
RCLLF_PLANT_REPLAY=/tmp/rec ros2 lf launch stamped_input_example replay   # replay it
```

`test/test_plant_record_system.py` checks a recording against values derived from the
feed, and `test/test_plant_replay_system.py` checks that a replay reproduces the
admitted inputs, the reaction order, the published values and the stop tag of its live
run. `test/test_plant_record_fixtures.py` runs the recording checks on recordings of
real runs in `test/fixtures/plant_record/`, with no generated system needed.
