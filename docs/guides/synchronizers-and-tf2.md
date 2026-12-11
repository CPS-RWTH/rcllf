# Use Synchronizers and tf2

A converted node can fuse two topics with a `message_filters` synchronizer and look
transforms up with tf2. rcllf fixes the order in which a synchronizer sees its inputs
and the logical times at which a lookup is evaluated, so both give the same result in
every run.

## ExactTime and ApproximateTime { #exacttime-and-approximatetime }

A node that fuses two topics with a two-input `message_filters::Synchronizer` and the
`ExactTime` or `ApproximateTime` policy converts without code changes. The real library
runs inside the node's LF reactions: each synchronizer input is an ordinary
subscription with its own reaction, and the library's policy and your callback run
inside it.

[Sensor fusion](../tutorials/sensor-fusion.md) runs `fusion_example`, which has an
`ExactTime` and an `ApproximateTime` node over the same two topics. The synchronizer in
its `ExactFusionNode` is the supported form:

```cpp
sub_a_.subscribe(this, "fusion/a");
sub_b_.subscribe(this, "fusion/b");
sync_ = std::make_shared<message_filters::Synchronizer<SyncPolicy>>(
  SyncPolicy(10), sub_a_, sub_b_);
sync_->registerCallback(
  std::bind(&ExactFusionNode::sync_callback, this,
    std::placeholders::_1, std::placeholders::_2));
```

The synchronizer sees its inputs in one fixed order in every run, so it forms the same
pairs and drops the same messages in every run. The order is:

1. by the logical time at which a message is delivered: its publish time plus the
   `after` delay of its input link;
2. at one logical time, input 0 before input 1, whatever order the node creates its
   subscriptions in;
3. for one input, publication order.

The pairs can differ from those of a stock ROS 2 run, which feeds the inputs in
wall-clock arrival order: that order depends on executor scheduling and on how long
other callbacks take. The claim, limit [L8](../guarantees/support-matrix.md#l8), is that
the converted synchronizer gives the same output as `message_filters` 4.11.17 fed with
the same messages in the order above.
[How it is checked](../guarantees/evidence.md#message-filters) describes the comparison
that the package `sync_oracle_showcase` runs.

### Requirements { #requirements }

The claim holds when the node meets all of these:

| Item | Requirement |
|---|---|
| Library | `message_filters` `4.11.17-*` and `rclcpp` `28.1.22-*`, any Debian build suffix |
| Shape | One `Synchronizer`, two plain `message_filters::Subscriber<M>` inputs, one `registerCallback`: the form [RCLLF-H003](../reference/diagnostic-codes.md#rcllf-h003) admits |
| Policy | `ExactTime` or `ApproximateTime` with the library defaults: age penalty 0.1, no `setMaxIntervalDuration`, no `setInterMessageLowerBound` |
| Queue size | A literal or a parameter that resolves to an integer of at least 1 |
| Inputs | Each input is an [admitted edge](../guarantees/delivery.md), so its publisher is inside the converted system. Every link into one input has the same `after` delay. The two inputs may have different delays. |
| Burst | At most the edge's declared number of publishes per logical time; a message beyond it is reported, not compared |
| Timestamps | `header.stamp` is data. It may repeat, run backwards or collide across inputs. |

Two events show only at run time, so generation accepts the node and the claim excludes
a run in which either occurs:

- a lost message (a dropped message on an edge inside one process);
- a burst above the declared bound.

### Inputs with different delays { #inputs-with-different-delays }

When the two inputs have different `after` delays, each message reaches the
synchronizer at its publish time plus its own input's delay. With `/radar/track` at
20 ms and `/camera/range` at 40 ms, a radar message published at 20 ms and a camera
message published at 0 ms both arrive at 40 ms, and the radar message goes first
because radar is input 0.

The input with the smaller delay can get ahead of the other one. Generation warns with
RCLLF-H003 `sync_queue_skew` when, during the delay difference, the early input can
deliver at least the queue size of messages: the synchronizer can then evict messages
that it would pair if both inputs had one delay. The warning names the number of
messages. Raise the queue size above it, or give both inputs one delay.

### What generation refuses { #sync-refusals }

The analyzer reports every synchronizer outside the shape above as
[RCLLF-H003](../reference/diagnostic-codes.md#rcllf-h003), and generation refuses it:
rate bounds, three or more inputs, `LatestTime`, `Cache`, `TimeSequencer` and chained
filters. For a synchronizer of the supported shape, generation then checks the inputs.
When an input would arrive in wall-clock order, generation stops with RCLLF-H003 and one
of these reasons:

| Reason | Cause | What to do |
|---|---|---|
| `sync_input_legacy:external` | The input's publisher is outside the converted system, for example a single node launched on its own. | Convert a launch file that contains the publishers too. |
| `sync_input_legacy:<reason>` | The input is a legacy edge, for example with `transient_local` QoS or a publisher whose burst bound is unknown. | Fix the named reason on the edge ([When it applies](../guarantees/delivery.md#when-it-applies), limit [L6](../guarantees/support-matrix.md#l6)). |
| `sync_input_delay_mixed` | Two publishers into one input have links with different `after` delays, so the messages of that input arrive out of their publication order. | Give every link into one input the same delay. |

## BoundedNearestToAnchor { #bna }

`BoundedNearestToAnchor` (BNA) is a `message_filters` policy that rcllf ships in the
package `rcllf_message_filters`. It pairs each message of an *anchor* input with the
*candidate* message of a second input whose header stamp is nearest, within a window of
`delta`.

!!! note "Status: experimental"
    BNA is generated and smoke-tested, and no evaluation run has measured it
    ([Support Matrix](../guarantees/support-matrix.md)). A node that uses it needs the
    `rcllf_message_filters` package to build, under rcllf and under stock ROS 2.

### Differences from ApproximateTime { #differences-from-approximatetime }

Choose BNA when you need a hard window and a decision for every anchor message: a
match, or a rejection with a reason. The cost is latency. BNA forms its pairs by its
own rules:

1. One anchor input, not a symmetric pivot.
2. A hard window `delta`, bounds included.
3. Nearest to the anchor with a stated tie-break, not the smallest set span with an age
   penalty.
4. A decision waits until the watermarks prove it final, when no later candidate can be
   nearer, so latency grows by about `delta`, the lateness of the inputs and one input
   period.
5. A timeout rejects the anchor. BNA never emits a partial or best-so-far set.
6. Evicting a message for capacity rejects the anchors that could have used it.
7. Every input message has one traced outcome.
8. Two inputs only.

### Use it in a node

You choose the policy in the node source; an existing `ApproximateTime` synchronizer
stays `ApproximateTime`.

```cpp
#include <rcllf_message_filters/bna_policy.hpp>

using Policy = rcllf_message_filters::sync_policies::BoundedNearestToAnchor<Anchor, Candidate>;
message_filters::Synchronizer<Policy> sync(
  Policy(delta_ns, lateness0_ns, lateness1_ns, capacity0, capacity1,
    retention_ns, timeout_ns),
  sub_anchor, sub_candidate);
sync.registerCallback(&Node::callback, this);
```

The parameters must be literals, so that the analyzer can read them:

| Parameter | Meaning |
|---|---|
| `delta` | The window. A candidate is a partner when its stamp is at most `delta` away from the anchor's stamp, bounds included. |
| `lateness0`, `lateness1` | How far behind its largest stamp an input may still deliver. An input's *watermark* is its largest stamp minus its lateness. |
| `capacity0`, `capacity1` | Messages kept per input. Evicting the oldest one rejects the anchors that could still have used it. |
| `retention` | How long a candidate waits for an anchor, from its admission. |
| `timeout` | How long an anchor waits for its decision, from its admission. |

Each input topic declares its `stamp_provenance` in `execution.yaml`, the source of its
header stamps: `lf_clock`, or `declared:<text>` for a source you describe in the text,
such as a sensor driver:

```yaml
subscriptions:
  bna_fusion:
    /bna/anchor:
      stamp_provenance: lf_clock
    /bna/candidate:
      stamp_provenance: lf_clock
```

Generation refuses a BNA input without the declaration: rcllf takes the stamp source
from it and records it in the resolved model, without checking the stamps. `lf_clock`
means that the publisher stamps with `now()`, which under rcllf returns the logical
time of the reaction. Generation reports `RCLLF-H010` (info) for every admitted BNA
synchronizer, as a reminder that its results follow the rules of BNA and not those of
`ApproximateTime`. A `message_filters` form that is neither this one nor a
[supported `ExactTime` or `ApproximateTime` synchronizer](#requirements) is refused with
[RCLLF-H003](../reference/diagnostic-codes.md#rcllf-h003).

### How BNA decides

1. An anchor is decided once both watermarks are past its stamp plus `delta`.
2. It then takes the nearest candidate within `delta`; on a tie, the earlier stamp wins.
   With no candidate in the window, it is rejected as `missing`.
3. A candidate that no pending or later anchor can reach is `SUPERSEDED`.
4. A message at or below its input's watermark is `LATE`.
5. An anchor still undecided at its timeout deadline is rejected with `timeout`. A
   candidate still unused at its retention deadline ends `EXPIRED`.
6. A deadline lies at the admission's logical time plus the timeout or retention, at
   microstep 0. An admission at a deadline's tag is seen before that deadline fires.

Every message ends with exactly one outcome, and the trace records it:

| Input | Outcome | Meaning |
|---|---|---|
| anchor | `MATCHED` | Paired with a candidate; the callback ran. |
| anchor | `REJECTED` | No pair. The reason is `missing`, `timeout`, `anchor_evicted`, `candidate_evicted` or another named reason. |
| candidate | `SELECTED` | Paired with an anchor. |
| candidate | `SUPERSEDED` | No anchor can reach it any more. |
| candidate | `EXPIRED` | Its retention ended unused. |
| candidate | `LATE` | It arrived at or below its input's watermark. |
| candidate | `OVERFLOW` | Evicted as the oldest candidate when the input held more than its capacity. |

When the node goes away, undecided anchors end `REJECTED` with the close reason
(`shutdown`, `epoch` or `cancelled`), open candidates end `FLUSHED`, and one `close`
record carries that reason and the tag.

Decisions happen at fixed logical times, also when no message arrives. Each input is
delivered like any admitted subscription, and the policy takes in a message at that
delivery's logical time. A generated reaction applies the timeout and retention
deadlines at their own logical times, including deadlines that no input message
reaches, such as the timeout of the last anchor. The time bound is in logical time:
each anchor is decided at its logical deadline, and how long that takes in wall-clock
time is not bounded.

Under stock ROS 2 the same source uses the steady clock in place of logical time and
one timer thread for the deadlines. All calls into the policy, the timer's included,
run under one mutex. The rules are the same, but which messages meet depends on arrival
order, so a stock run is not reproducible.

### Lost messages and `max_stamp_lag`

A missing message on an input runs the subscription's `deadline` and `message_lost`
callbacks, each exactly once ([Message delivery](../guarantees/delivery.md)), and the
policy records a `missing` trace line for it. By default the input's watermark stays
where it is. An anchor that waited for the lost candidate then waits for the next
delivered candidate, or for its timeout.

An `lf_clock` input may declare, with the optional key `max_stamp_lag`, how far its
stamps lie below their publish time. Generation refuses the key on a `declared:<text>`
input.

```yaml
subscriptions:
  bna_fusion:
    /bna/candidate:
      stamp_provenance: lf_clock
      max_stamp_lag: 0 ms
```

With it, a lost message counts as a stamp of at least its publish time minus
`max_stamp_lag`. The watermark rises to that value when the loss is reported, and
pending anchors are decided there. `0 ms` fits a publisher that stamps with `now()` in
the reaction that publishes. A stamp taken in an earlier reaction, or forwarded by a
relay, lies below the publish time and needs the largest such gap.

**A lag that is too small makes the policy decide too early.** It then rejects a later
candidate inside the window as `LATE`. rcllf takes the declared lag as given and checks
no stamp against it.

### In a federation { #bna-federation }

Under `--federate`, an input from another federate is a cross-federate admitted edge,
and BNA works as in one process, under
[centralized and decentralized coordination](federation.md#coordination-mode). Two
differences follow from the link:

- **An anchor exactly at its timeout can be rejected in a federation and matched in one
  process.** A message from another federate enters the policy one microstep after the
  link delivers it, while a deadline stays at microstep 0. A message that arrives at a
  deadline's logical time therefore enters just after the deadline.
- Under decentralized coordination, a record that arrives after its tag is reported
  lost, and messages sent in one burst share a microstep. The
  [budget check](federation.md#budget-check) refuses a link whose delay and offset do
  not cover its worst delivery.

### Run the example { #bna-example }

`packages/src/bna_example` has an anchor sensor, a candidate sensor and a BNA fusion
node. It drives every outcome from a fixed table of candidates. Its README derives the
expected outcomes by hand, for one process and for a federation with one federate per
node.

The package is outside the default build, so name it in
[`ENTRYPOINT_PACKAGES`](../reference/environment-variables.md#entrypoint_packages). The
program runs until you stop it:

```bash
docker compose run --rm -e ENTRYPOINT_PACKAGES=bna_example dev bash -c \
  'colcon lf --package bna_example && ros2 lf launch bna_example bringup'
```

The terminal shows the trace lines, prefixed `RCLLF_BNA`. The first two are the
parameters and the admission of the first anchor:

```text
[Bringup-1] RCLLF_BNA {"ev":"params","sync":0,"epoch":10403944782035913331,"delta":20000000,"lateness":[0,30000000],"capacity":[4,4],"retention":350000000,"timeout":300000000}
[Bringup-1] RCLLF_BNA {"ev":"admit","sync":0,"input":0,"stamp":1795774719673914138,"key":"10403944782035913331:010f7fc4d402a11c0000000000003e03:1","tag":[1795774719673914138,0]}
```

`params` repeats the constructor's values in nanoseconds. `admit` records one message
entering the policy: `input` 0 is the anchor, `stamp` its header stamp, `tag` the
logical time and microstep at which it entered, and `key` names the message as
`<run epoch>:<writer>:<ordinal>`, where the ordinal counts per writer.

Each record is one JSON line on stderr. The kinds are `params`, `admit`, `missing`,
`wake`, `decision`, `sample` and `close`. `lf_eval.bna` holds a standalone oracle and a
comparator. `bna_replay`, in `rcllf_message_filters`, replays the input records of a
trace through the C++ policy.
`scripts/bna_runs_check.sh` checks repeated runs of `bna_example` with both.

## tf2 lookups { #tf2-lookups }

rcllf leaves the computation of every transform to tf2 and decides **when** the tf2
Buffer receives new transforms and **when** a lookup is evaluated. Both happen at fixed
logical times, so a lookup sees the same Buffer content in every run and gives the same
result.

### The supported form { #the-supported-form }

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

### What a lookup returns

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

### Set the wait bound in `execution.yaml`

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

### What generation refuses { #what-generation-refuses }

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
| `tf2_clock_mismatch` | The Buffer is not made with the node's own `get_clock()`, or no node of the system publishes the listener's `/tf` or `/tf_static` and `execution.yaml` does not declare it. | Use a Buffer on the node clock. Broadcast the transforms from a node of the system, or declare the topic as an [external `/tf`](external-topics.md#external-tf). |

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

The message is cut here; it ends with the `acknowledged_hazards` option.

### Run the example { #the-showcase }

`packages/src/tf2_acq_example` runs seven lookups, the cases T1 to T7: interpolation, a
stamp equal to a sample, a wait of one `/tf` period, a timeout, a static frame, an
unknown frame and a stamp past the last sample. Its README derives each outcome by
hand, and the showcase check compares a run with that table
([How it is checked](../guarantees/evidence.md#tf2)). The package is outside the default
build, so name it in
[`ENTRYPOINT_PACKAGES`](../reference/environment-variables.md#entrypoint_packages):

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

### Limits { #tf2-limits }

- **`/tf` from outside the system**, for example a bag or a driver in another process,
  reaches the Buffer when `execution.yaml` declares it as a
  [stamp-anchored external topic](external-topics.md#external-tf). An undeclared `/tf`
  from outside, or one anchored at its arrival, is refused with `tf2_clock_mismatch`.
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

- [Talk to nodes outside rcllf](external-topics.md): `/tf` and every other topic from
  outside the system.
- [Resolved Configuration Model](https://github.com/CPS-RWTH/rcllf/blob/main/docs/internals/resolved-model.md):
  the records the analyzer writes for each lookup and its stamp.
