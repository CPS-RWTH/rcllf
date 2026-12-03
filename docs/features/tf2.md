# tf2 Lookups

rcllf leaves the computation of every transform to tf2 and decides **when** the tf2
Buffer receives new transforms and **when** a lookup is evaluated. Both
happen at fixed logical times, so a lookup sees the same Buffer content in every run and
gives the same result.

## The supported form

A node that only broadcasts transforms (`TransformBroadcaster`,
`StaticTransformBroadcaster`) converts unchanged: its `/tf` is an ordinary publisher.

A node that looks transforms up converts when it has a
`tf2_ros::TransformListener(*buffer, this)` member and looks transforms up through
`rcllf_tf2::AcquisitionLookup`:

```cpp
#include "rcllf_tf2/acquisition_lookup.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
listener_ = std::make_shared<tf2_ros::TransformListener>(*buffer_, this);
lookup_ = std::make_shared<rcllf_tf2::AcquisitionLookup>(
  *buffer_, this, 55ms, rcllf_tf2::OnTimeout::reject());

lookup_->request("world", "sensor_link", msg->header.stamp,
  [this](const rcllf_tf2::Result & r) { /* r.outcome, r.transform */ });
```

Add `rcllf_tf2` to the package's dependencies, and construct all three objects in the
node's constructor. Three rules apply to the code that uses them:

- **Publish from a timer or subscription callback, not from the outcome callback.**
  The outcome callback runs inside the reaction that decided the outcome, and that
  reaction may not publish. Store the result and publish it from a timer or
  subscription callback of your node.
- **Ask for a stamp on the node's clock.** Pass the node's `now()` (or
  `get_clock()->now()`), or the `header.stamp` of a message that the node receives in
  a subscription callback. Under rcllf the Buffer runs on the node clock, which returns
  logical time.
- **Request from a callback.** A request made outside a callback that LF runs, for
  example from a thread of your own, throws `std::logic_error`.

## What a lookup returns

`request(target, source, stamp, callback)` is evaluated at the logical time of the
request. When tf2 cannot answer yet, it is evaluated again after every later `/tf` or
`/tf_static` message the node receives, until its deadline: the request's logical time
plus the wait bound (55 ms in the example). Every request ends with exactly one
outcome:

| Outcome | When |
|---|---|
| `ok` | tf2 returns the transform at `stamp`, at the request or at a later `/tf` message before the deadline. |
| `reject` or `fallback:<name>` | At the deadline, tf2 would still have to extrapolate. The `on_timeout` argument picks the outcome: `OnTimeout::reject()`, `::failure()` or `::fallback(name)`. |
| `failure` | At the deadline, tf2 reports another error, for example an unknown frame. |

A lookup answers for the requested stamp only, never with the latest transform in its
place. A stamp of 0 (tf2's "latest") or below ends in `failure` at once. The deadline is a
logical time, and waiting for it never blocks an LF worker thread. The wait in
wall-clock time is recorded in the trace; rcllf makes no promise about its length.

Transforms reach the Buffer at fixed logical times. rcllf takes the listener's callback
group off tf2's own thread before the first tag. The analyzer adds `/tf` and
`/tf_static` subscriptions to the node, named `tf_ingest_via_<member>`. Each `/tf`
message reaches the Buffer through `setTransform` inside an LF reaction, one microstep
after the broadcaster's logical time.

## Set the wait bound in `execution.yaml`

The wait bound and `on_timeout` are constructor arguments, and the analyzer reads them
as literals. `execution.yaml` can set both per node; the file then wins over the
literals:

```yaml
nodes:
  acq_sampler:
    tf2:
      wait_bound: 125 msec        # an LF time literal, > 0
      on_timeout: failure         # reject | failure | fallback:<name>
```

- Either key alone is allowed.
- The keys apply to every `AcquisitionLookup` of the node, with no key per member.
- Under rcllf the lookup logs at construction:
  `rcllf_tf2: execution.yaml nodes.<node>.tf2 sets wait bound ... (constructor literal ...)`.
  Under stock ROS 2 the constructor literals stay in force.
- Loading the file fails on a `tf2` block for a node without an admitted
  `AcquisitionLookup`, an unknown key, a bound that does not parse or is 0, and any
  other `on_timeout` value.
- A fallback name is printable ASCII without spaces, quotes or backslashes. The whole
  `on_timeout` value is at most 255 characters.

## What generation refuses

Generation refuses every use of tf2 outside the supported form with
[RCLLF-R002](../reference/diagnostic-codes.md#rcllf-r002) and a subcode that names the
change to make. Listing RCLLF-R002 under `acknowledged_hazards` lets generation go on,
without the guarantee.

| Subcode | Cause | What to change |
|---|---|---|
| `tf2_direct_lookup` | `buffer->lookupTransform(...)` or `canTransform(...)` without a timeout, or with zero. It answers with whatever the Buffer holds when the reaction runs, the latest transform for `TimePointZero`. | Use `rcllf_tf2::AcquisitionLookup`. |
| `tf2_blocking_lookup` | `lookupTransform` or `canTransform` with a non-zero timeout, or any `waitForTransform`. It waits for a `/tf` message that only a later reaction can deliver, so it blocks the LF worker. | Use `rcllf_tf2::AcquisitionLookup` with a wait bound. |
| `tf2_listener_unadmitted` | The listener does not have the supported form: no node argument, `spin_thread = false`, custom QoS or options, made outside the constructor, or a second listener. Also a Buffer or listener spelled through a macro, alias or deduced type; a `tf2_ros` header included without a listener in the node's files; an `AcquisitionLookup` whose wait bound is not a positive `std::chrono` literal, without a listener, or on a Buffer the listener does not feed. | Make one `TransformListener(*buffer, this)` member in the constructor. |
| `tf2_stamp_mismatch` | The request stamp comes from a clock that is not the node's, or it is the `header.stamp` of a message from outside the system that is not [anchored at its stamp](external-topics.md#anchoring-a-topic-at-headerstamp). | Use `now()`, or the `header.stamp` of an input from inside the system or of a stamp-anchored input. |
| `tf2_stamp_unknown` | The analyzer cannot follow where the stamp comes from, or it sees no `request` call in the node's files. | Pass `now()`, `msg->header.stamp` in the subscription callback, or a variable set from one of them. |
| `tf2_clock_mismatch` | The Buffer is not made with the node's own `get_clock()`, or no node of the system publishes the listener's `/tf` or `/tf_static` and `execution.yaml` does not declare it. | Use a Buffer on the node clock. Broadcast the transforms from a node of the system, or declare the topic as in [External `/tf`](#external-tf). |

The analyzer follows the stamp argument of every `<member>->request(...)` call through
`rclcpp::Time(...)`, added or subtracted durations, and local variables or members set
from one source. Every other clock (`RCL_SYSTEM_TIME`, `RCL_STEADY_TIME`, `std::chrono`
clocks, a separate `rclcpp::Clock`) is `tf2_stamp_mismatch`. A constant, or a variable
set from two sources, is `tf2_stamp_unknown`. The analyzer takes the `header.stamp` of
a message from inside the system as it is: the stamp is whatever the publishing node
writes.

For example, the test fixture `tf_listener_example` (in `packages/src/fixtures`, so
name it in `ENTRYPOINT_PACKAGES`) looks a transform up directly with
`lookupTransform`. After
`colcon lf-analyze --package tf_listener_example`, the command
`colcon lf-generate --package tf_listener_example` exits 1 with:

```text
Error: generation refused, RCLLF-R002 tf2_direct_lookup: tf_listener tf_buffer_->lookupTransform at tf_listener_node.cpp:44 answers with what the Buffer holds at that instant (the latest transform for TimePointZero) and bypasses the bounded acquisition-time request; request the transform through rcllf_tf2::AcquisitionLookup, which answers for the stamp with a bounded wait (or list RCLLF-R002 in acknowledged_hazar...
```

The message is cut here; it ends with the `acknowledged_hazards` option named above.

## Try it { #the-showcase }

`packages/src/tf2_acq_example` runs seven lookups, the cases T1 to T7: interpolation, a
stamp equal to a sample, a wait of one `/tf` period, a timeout, a static frame, an
unknown frame and a stamp past the last sample. Its README derives each outcome by
hand, and the showcase check compares a run with that table
([How the Guarantees Are Checked](../design/evidence.md#tf2)). The package is outside
the default build, so name it in [`ENTRYPOINT_PACKAGES`](../reference/docker.md):

```bash
docker compose run --rm -e ENTRYPOINT_PACKAGES=tf2_acq_example dev bash -c \
  'colcon lf --package tf2_acq_example && ros2 launch lf_generated_tf2_acq_example_bringup lf_bringup.launch.py'
```

The program runs until you press Ctrl-C. It logs a start line, then its requests from a
30 ms timer; T2 and T5 share a tick:

```text
[INFO] [1795774772.019844437] [acq_sampler]: ACQ_START t0=1795774772018377687
[INFO] [1795774772.078989849] [acq_sampler]: ACQ_REQ case=T1 id=1
[INFO] [1795774772.108794929] [acq_sampler]: ACQ_REQ case=T2 id=2
[INFO] [1795774772.108966049] [acq_sampler]: ACQ_REQ case=T5 id=3
...
```

The lookup writes one `RCLLF_TF2 {json}` line per request (`tf_request`) and per
outcome (`tf_outcome`), and a `tf_open_at_shutdown` line for a request still open at the
end. Each line names the node, the lookup (0 for the node's first `AcquisitionLookup`)
and the request id, which counts per lookup. Request and outcome also carry the
Buffer's available time range for the frame pair at that moment, `oldest_common` and
`latest_common` in ns: `null` when tf2 cannot connect the frames, `"unavailable"` when
the path holds no single exact range (a reparented child frame, or a dynamic link
stamped only at 0). Under rcllf each line is also an LTTng event of the `rcllf`
provider,
[`tf2_request` and `tf2_outcome`](../reference/trace-schema.md#tf2_request-and-tf2_outcome).
The transform itself is only in the JSON line.

## External `/tf` { #external-tf }

`/tf` from outside the system, for example a bag or a driver in another process,
reaches the Buffer when `execution.yaml` declares it as a
[stamp-anchored external topic](external-topics.md#external-tf). An undeclared `/tf`
from outside, or one anchored at its arrival, is refused with `tf2_clock_mismatch`.

## Limits

- **A broadcaster outside the system is ignored once a node inside publishes `/tf`.**
  Then `/tf` counts as a topic of the system, and the listener is admitted. rcllf
  delivers only messages of publishers that the system's own records name. It counts
  the messages of any other publisher as `UNRESOLVED`, and their transforms never reach
  the Buffer. Move that broadcaster into the system.
- **Under stock ROS 2** the lookup runs the same rules with a 5 ms wall-clock poll. The
  outcomes of cases that depend on timing may differ from those under rcllf.
- **Transforms received during construction.** Before the first tag, rcllf removes the
  listener's subscriptions from tf2's own thread. A transform that tf2 took during node
  construction, before this finished, has already reached the Buffer outside LF.
  Afterwards tf2 takes nothing.

??? note "Startup checks of the listener"

    rcllf starts the LF tags only after both listener subscriptions have left the wait
    set of tf2's executor and the callback group has stayed non-runnable. It refuses to
    start if that takes more than 1 s, or if tf2's executor does not hold both
    subscriptions before the removal. If the group ever becomes runnable again, rcllf
    logs a `tf_ingress_reattached` record, which fails the showcase check.

## Next steps

- [External Topics](external-topics.md): `/tf` and every other topic from outside the
  system.
- [Resolved Configuration Model](../reference/resolved-model.md#tf2-records): the
  records the analyzer writes for each lookup and its stamp.
- [Simulated Plants](plants.md): a simulator stepped by a node of the system.
