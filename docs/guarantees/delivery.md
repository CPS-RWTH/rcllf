# Message delivery

On an admitted edge, each publish produces exactly one run of the subscriber's callback,
at a fixed tag, with exactly the message that this publish produced, in every run of the
program. When the message is not there in time, rcllf runs the subscription's event
callbacks at the same tag and reports the message as missing.

Four words carry this guarantee:

- An *edge* is one publisher-to-subscriber connection on a topic.
- An *admitted edge* is an edge whose publisher meets the two conditions in
  [When an edge is admitted](#when-it-applies).
- A *legacy edge* is an edge that does not meet them. Its callback takes the sample
  that the DDS reader holds when the callback runs, which is how a stock ROS 2 executor
  delivers every edge. Which sample that is, and how many there are, depends on DDS
  timing ([Legacy edges](#stale-or-no-message)).
- A *sample* is one message as the subscriber's DDS reader holds it.

## What an admitted edge guarantees { #what-it-guarantees }

For an admitted edge with an `after` delay d (0 by default):

- The subscriber's callback runs once per publish. Zero publishes give zero runs.
  Three publishes in one callback give three runs at one logical time, in publication
  order.
- Each run receives the sample that its publish produced. rcllf matches them by the
  publisher and the publish's sequence number.
- A publish at logical time t is delivered at its *release tag* t + d. With d = 0 on an
  edge inside one process, that is the publication's own tag. On an edge between two
  [federates](../guides/federation.md), and on an edge from a node to itself, it is the
  next microstep.
- Each publish ends with exactly one [outcome](#outcomes): `MATCHED` when the sample
  was delivered, or a missing outcome when it was not there in time.
- When the program stops, it prints one summary line per process, the *reconcile*
  line. It counts how many publishes each edge expected and how each one ended.

## When an edge is admitted { #when-it-applies }

`colcon lf-generate` decides for each edge whether it is admitted and writes the result
to `correspondence.json` in the generated package. An edge is admitted when both of
these hold:

1. The publish comes from a timer or subscription callback.
2. The generator knows how many messages that callback publishes at most per run, the
   *burst bound*. The analyzer proves the bound from the code where it can. Where it
   cannot, you declare it with a key such as `max_publishes_per_invocation`
   ([Keys for publication correspondence](../reference/execution-yaml.md#correspondence-bounds)).

A private, non-virtual member function that publishes counts as part of the callbacks
that call it. A helper with an unknown caller, or one called from the constructor,
leaves its edges legacy.

An edge stays legacy when your code does one of the following. The reason is written to
`correspondence.json` and to the startup log.

| What your code does | Reason in the log | What to change |
|---|---|---|
| Publishes from a callback that is neither a timer nor a subscription callback, for example a service handler | `publisher_callback_kind` | Publish from a timer or subscription callback. |
| Publishes the topic from callbacks in more than one callback group | `publisher_callback_split` | Move the publishing callbacks into one group. |
| Publishes a serialized message | `unsupported_api` | Publish the typed message. |
| Publishes in a loop or a lambda, so the burst bound is unknown | `burst_unbounded` | Set `max_publishes_per_invocation`. |
| Publishes from a timer whose period the analyzer cannot read | `period_unknown` | Use a literal period. |
| Publishes from a subscription callback whose input rate is unknown | `rate_unbounded` | Set `min_input_period_ms` on that subscription. |
| Uses `transient_local` QoS on the topic | `transient_local` | See [RCLLF-H018](../reference/diagnostic-codes.md#rcllf-h018). |
| Has two subscriptions on the topic with the same callback in one node | `ambiguous_endpoint` | Use one subscription. |
| Is one of several publishers into a subscription, and another of them is refused | `fan_in_member_refused` | See [Several publishers into one subscription](#several-publishers-into-one-subscription). |

With [decentralized coordination](../guides/federation.md#coordination-mode), two
further edges stay legacy: a cross-federate edge with `after 1 nsec`, and an edge that
feeds a [BoundedNearestToAnchor synchronizer](../guides/synchronizers-and-tf2.md) over
a federation link.

To make every legacy edge an error, set `require_admitted: true` in `execution.yaml`.
`colcon lf-generate` then stops and names each legacy edge with its reason.

At startup, the program checks the transport of every admitted edge. It exits with
code 1, before the first tag, when one of these holds:

- The ROS middleware is not `rmw_fastrtps_cpp`.
- The publication mode is not synchronous.
- A Fast DDS XML profile is configured.
- Intra-process communication is on.
- An endpoint of the edge is not VOLATILE.

An admitted edge therefore either runs with its guarantee or does not run. It never
falls back to the legacy behavior.

## How you see it { #how-you-see-it }

`colcon lf --package pubsub_example` writes `correspondence.json` into the generated
package, with one entry per edge:

```bash
cat lf-generated/lf_generated_pubsub_example_bringup/correspondence.json
```

```json
[{"id": 0, "topic": "/sensor_data", "pub": "PublisherNode", "sub": "SubscriberNode", "delay_ns": 0, "status": "admitted", "reason": null}]
```

ROS 2 carries the message itself over DDS. The LF connection of an admitted edge
carries how many messages the publishing reaction published, so the receiving reaction
runs the callback once per message. In the generated LF program (`lf/Bringup.lf`), the
edge is an output port of type `rcllf_corr_t`, here `corr_e0` for edge 0. The
publishing reaction sets the port only when the callback published, with the number of
publishes. The connection in the main reactor has no `after` delay:

```lf
reaction(t_timer_callback) rcllf_bound -> corr_e0 {=
    ros2_lf_invoke_timer(self, RID_PublisherNode_timer_callback);
    { uint32_t n = ros2_lf_corr_emit(self, 0); if (n > 0) { rcllf_corr_t c = {0, n}; lf_set(corr_e0, c); } }
=}
...
publisher_node.corr_e0 -> subscriber_node.corr_e0
```

On the subscriber's side, a reaction called the *drain* reads these counts and runs the
callback once per publish at t + d.

At startup the program logs each admitted edge:

```bash
ros2 lf launch pubsub_example bringup
```

```text
[ros2_lf_binding.corr]: rcllf corr: edge 0 is local, decided when its publish returns, no cutoff
[ros2_lf_binding.corr]: rcllf corr: admitted edge 0 PublisherNode -> SubscriberNode on '/sensor_data' (d = 0 ns, T = 100000000 ns, L = 200000000 ns, B = 1, retain = 2, carrier = 1, reader depth 10, user 10, reader reliable, join blocking)
[ros2_lf_binding.corr]: rcllf corr: run_epoch 910612842231703590, 1 admitted edge(s), 0 legacy edge(s)
```

The first line says that the edge is inside one process. The second line gives the
edge's [bounds](../reference/execution-yaml.md#correspondence-bounds):

- `d` is the `after` delay.
- `T` is the edge's `maxwait_ms`, here the default 100 ms. On an edge between
  processes it sets the [cutoff](#between-processes-the-cutoff). On this edge it only
  sizes `L` and `retain`.
- `L` is the worker lag bound: how far wall-clock time may run ahead of the drain's
  logical time before the run fails.
- `B` is the burst bound.
- `retain` and `carrier` are the buffer sizes rcllf derived from these bounds.

When you stop the program with Ctrl+C, the reconcile line reports each edge:

```text
[ros2_lf_binding.corr]: rcllf corr: {"event":"reconcile",...,"edges":[{"edge":0,"delay_ns":0,"timeout_ns":100000000,"expectations":15,"outcomes":{"MATCHED":15},...,"missing_total":0,...}],...,"missing_total":0,"reconciled":true}
```

The edge expected 15 publishes, and all 15 ended `MATCHED`.
[What the log says](#what-the-log-says) explains the two verdict fields.

With [`RCLLF_TRACE_CALLBACKS=1`](../reference/environment-variables.md#rcllf_trace_callbacks),
each step is also a JSON line: `emit` when the publisher's reaction counts a publish,
`sample` when the subscriber's reader takes the sample, and `dispatch` when the
callback runs:

```bash
RCLLF_TRACE_CALLBACKS=1 ros2 lf launch pubsub_example bringup
```

```text
[ros2_lf_binding.trace]: {"event":"corr","kind":"emit","edge":0,"count":1,"elapsed":0,"microstep":0,"tokens":[{"gid":"010f7fc4330622140000000000003e03","ordinal":1}]}
[ros2_lf_binding.trace]: {"event":"corr","kind":"dispatch","edge":0,"gid":"010f7fc4330622140000000000003e03","ordinal":1,"outcome":"MATCHED","elapsed":0,"microstep":0,...}
```

`gid` names the publisher and `ordinal` numbers its publishes. Every field of these
records is listed under
[Correspondence JSON records](../reference/trace-schema.md#correspondence-json-records).

## When a message counts as missing { #when-a-message-is-missing }

Every publish on an admitted edge creates an expectation: the subscriber's callback
runs with exactly that sample at the release tag. A message is *missing* when its
sample is not there in time for that run. An edge inside one process is decided when
the publish returns. An edge between processes has a cutoff.

### Inside one process: present or the run fails { #inside-one-process-present-or-the-run-fails }

An edge inside one process, or one federate, has no time limit. The publishing thread
takes the sample into the subscriber's reader before its `publish` call returns. The
edge is decided at that moment: the sample is there, or the publication ends `LOST`, is
counted as `local_undelivered`, and the run fails with exit code 3. The reconcile line
of such an edge reads `local_now: true` and `cutoff: none`. This is the LF meaning of a
connection inside one program: a value is present or absent at its tag, and wall-clock
time plays no part.

On such an edge `maxwait_ms` only sizes two internal bounds, the worker lag bound and
the number of samples rcllf retains. Under sustained overload the edge delivers its
messages late and drops none. When the program falls behind its logical time by more
than the [worker lag bound](../reference/execution-yaml.md#correspondence-bounds)
`max_worker_lag_ms`, the run ends with `worker_lag_exceeded` and exit code 3.

### Between processes: the cutoff { #between-processes-the-cutoff }

A sample that travels between two federates can arrive late. Each publication on such
an edge gets a *cutoff*, the latest time at which its sample still counts. It is
computed when the message is published:

```
cutoff = t + max(0, d) + T + eps
```

- t is the publication's logical time.
- d is the edge's [`after` delay](../reference/execution-yaml.md#per-connection-after-delays).
- T is the subscription's `maxwait_ms`, 100 ms by default.
- eps is the bound on the clock offset between the two hosts. It is 0 between
  federates on one host. Between hosts it is the value of
  [`ROS2_LF_XFED_CLOCK_BOUND_NS`](../reference/environment-variables.md#ros2_lf_xfed_clock_bound_ns).

The time that counts is the moment the subscriber's reader took the sample in, on the
subscriber's own clock: it must lie strictly before the cutoff. The moment the worker
thread processes the sample, and the moment the publisher's record arrives, play no
part.

A sample that misses its cutoff stays away from the subscription callback. The run at
the release tag ends with one of the four missing [outcomes](#outcomes). Which of the
four appears can depend on wall-clock timing. What the node sees is the same for all
four.

While the subscriber waits for a sample, its logical time stays where it is, and every
later tag of the program waits too, because LF runs the reactions of one tag before the
next tag. A loss on a cross-federate edge is therefore detected at its cutoff. The wait
costs latency, and in exchange a sample that arrived in time is never reported
missing.

### Counting the cutoff from the tag { #counting-the-cutoff-from-the-tag }

The cutoff counts from the publication's logical time, not from the wall-clock time at
which the publisher ran. A publisher that falls behind its logical time therefore makes
its messages late downstream, and the receiver reports them missing. Each hop's
`maxwait_ms` must cover the timeouts upstream of it plus the execution time in between,
so timeouts grow per hop.

Example: a chain S -> A -> B of three federates, with 10 ms timers, d = 0 and
T = 50 ms on both edges. S stalls for 60 ms in its tick at logical time 1000 ms.

| Sample | Cutoff | Arrives | Result |
|---|---|---|---|
| S's 1010 ms message at A | 1010 + 50 = 1060 ms | after 1060 ms, since S runs 60 ms late | missing at A |
| A's 1010 ms message at B | 1010 + 50 = 1060 ms | after 1060 ms, since A waited for S until 1060 ms | missing at B |
| the same, with B's T = 100 ms | 1010 + 100 = 1110 ms | about 1060 ms | on time |

With d = 30 ms on the A -> B edge, B receives A's message from logical time t at
t + 30 ms, and its cutoff is t + 30 + 50 = t + 80 ms.

### Keep a late message from holding the program { #not-waiting-join-deferred }

`join: deferred` in `execution.yaml` lets a subscription run without waiting on its
cross-federate edges. Its callback runs at the cutoff, publish tag + d + T, instead of
the release tag. A lost sample then holds no other reaction. The cost is latency: every
sample of the edge reaches the callback T later. The cutoff rule stays the same, so
which samples make it can still differ between runs when an arrival races the cutoff.
`deferred` on an edge inside one federate is a generation error.

## Outcomes { #outcomes }

The reconcile line and the trace use these names for the outcome of a publish:

| Outcome | Meaning | Missing? |
|---|---|---|
| `MATCHED` | The callback ran with the published sample. | no |
| `TIMED_OUT` | The subscriber waited until the cutoff, and the sample did not arrive. | yes |
| `NOT_READY` | The subscriber ran after the cutoff had already passed, and the sample was not there. | yes |
| `LOST` | rcllf knows the sample cannot arrive, for example because the publish did not reach the reader inside one process. | yes |
| `OVERFLOW` | The subscriber's buffer for this edge was full, so the sample was dropped. | yes |
| `EPOCH_CLOSE` | The program stopped before the sample was delivered. | no |
| `SCHEDULE_REFUSED` | The delivery would have fallen after the stop tag, so LF did not queue it. | no |
| `READER_REPLACED` | A lifecycle node replaced the subscription before the sample was taken. | no |

The trace stores each outcome as a number. The
[trace schema](../reference/trace-schema.md#codes) lists every code, including those
that occur only in the trace.

## What the node sees { #what-the-node-sees }

At the release tag of a missing message, in the reaction that would have run the
subscription callback, rcllf calls the subscription's event callbacks:

| Registered in `SubscriptionOptions::event_callbacks` | Called with |
|---|---|
| `deadline_callback` | `QOSDeadlineRequestedInfo{total_count = n_d, total_count_change = 1}` |
| `message_lost_callback` | `QOSMessageLostInfo{total_count = n_l, total_count_change = 1}` |

`n_l` counts the missing messages on this subscription in this run. `n_d` counts the
missing messages and the [silent deadline windows](#a-producer-that-falls-silent), so it
equals `n_l` until the first silent window. Both are counts in logical time, never the
DDS status.

```cpp
rclcpp::SubscriptionOptions options;
options.event_callbacks.deadline_callback =
  [this](rclcpp::QOSDeadlineRequestedInfo & info) {use_last_known_value(info.total_count);};
options.event_callbacks.message_lost_callback =
  [this](rclcpp::QOSMessageLostInfo & info) {count_gap(info.total_count);};
sub_ = create_subscription<Msg>("/topic", qos, cb, options);
```

- When both are registered, both run, the deadline callback first.
- When only one is registered, only that one runs.
- When neither is registered, nothing runs. The log and the trace still report the
  missing message.
- A publish from inside either callback belongs to the same reaction and tag as a
  publish from the subscription callback.
- After shutdown has begun, no callback runs. If the deadline callback starts the
  shutdown itself, for example with `rclcpp::shutdown()`, the `message_lost_callback`
  of the same message is skipped.

The node code is the same as under stock ROS 2, and the event callbacks run at a fixed
logical time.

Under stock ROS 2, DDS raises deadline and sample-lost events in wall-clock time and an
executor runs the callbacks. Under rcllf no node is added to an executor, so these DDS
events reach no callback. rcllf calls the callbacks for two events in logical time: a
missing message, and a [silent deadline window](#a-producer-that-falls-silent). A
`.deadline(p)` in the QoS sets the length of the silent window. `maxwait_ms` stays as
configured.

## What the log says { #what-the-log-says }

A missing message is logged when it is decided, whether or not the node registered a
callback:

```
[WARN] [ros2_lf_binding.corr]: rcllf corr: edge 0: writer 01000000... ordinal 7 TIMED_OUT
  (publish tag 600000000 ns): the sample never reached its reaction and is missing
  (1 missing on this edge so far, 1 since the last line; at most one line per edge
  per 1000 ms, the record at stop lists them all)
```

`writer` names the publisher and `ordinal` numbers its publishes. The first missing
message of an edge prints at once. Later ones print at most one line per edge per
second, with the count since the last line, so a 1 kHz edge with a dead writer logs one
line a second.

At shutdown, the reconcile line of each process lists a `missing_total` and a `missing`
list per edge. Two of its fields give the verdict:

| Field | Meaning |
|---|---|
| `reconciled` | Every expected message ended with exactly one outcome, as delivered or as reported missing. The exit code and the `run_end.reconciled` trace field carry the same verdict. |
| `missing_total` | The missing messages of all edges (`NOT_READY`, `TIMED_OUT`, `LOST`, `OVERFLOW`). |

A run can be reconciled and still have missing messages. `"reconciled": true` beside
`"missing_total": 3` means that rcllf knows exactly which three went missing. A tool
that tests for "no fault" checks both fields.

<a id="trace"></a>
With `RCLLF_TRACE_CALLBACKS=1`, three
[JSON records](../reference/trace-schema.md#correspondence-json-records) report missing
messages and silent windows:

- The `dispatch` record of a missing message carries `missing_hook`, the first callback
  that ran (`deadline`, `message_lost`, `none` or `shutdown`), and `missing_hooks`, the
  list of every callback that ran, in call order.
- One `missing_hook` record per missing message whose callbacks ran, with `total`
  (`n_l`) and `hooks` (the same list).
- One `silence_deadline` record per silent deadline window, with the window's bounds,
  `period_ns`, `hook` (`deadline`, `inactive` or `shutdown`) and `total` (`n_d`).

## A producer that falls silent { #a-producer-that-falls-silent }

A missing message needs a publish to be named. A producer that never publishes, or
stops, leaves no record, so it needs a deadline of its own. A subscription declares its
input periodic when its QoS carries a `.deadline(D)` and it registers a
`deadline_callback`. On such a subscription rcllf keeps a window of length D in
logical time:

- The window starts at the tag of the last message delivered on the subscription,
  received or missing, from any publisher of a fan-in group. Before the first message
  it starts at the start tag.
- When no message is delivered up to and including tag `(t_ref + D, 0)`, the
  `deadline_callback` runs at `(t_ref + D, 0)` with
  `QOSDeadlineRequestedInfo{total_count = n, total_count_change = 1}`. It runs again at
  `(t_ref + 2 D, 0)`, `(t_ref + 3 D, 0)`, and so on while the silence lasts.
  `message_lost_callback` does not run, because nothing was lost.
- Messages released at the window's end tag are delivered first, so a message exactly
  D after the last one closes the window in time.
- A missing message counts as a delivery: its own deadline callback runs at its tag,
  and that tag restarts the window. A stream of period P < D that loses one sample gets
  exactly one deadline call.
- No window ends after the stop tag.
- A fan-in group shares one window, because a topic without keys is one DDS instance.
- The first silent window of each subscription logs a warning.

This works like the DDS requested deadline, with one difference: DDS starts its timer
at the first sample, so stock ROS 2 reports nothing for a stream that never starts.
rcllf starts the first window at the start tag and reports a silent stream at `t0 + D`.

## Several publishers into one subscription { #several-publishers-into-one-subscription }

Several admitted edges into one subscription form a *fan-in group*. The publishers can
be two instances of one class or different nodes. They share one reader and one
delivery order. Messages are delivered sorted by:

1. the release tag, which is the publication's tag plus d;
2. on an equal release tag, the publisher's *rank*. The rank is the position of the
   publisher's LF instance name in alphabetical order. Generation fixes the ranks for
   the whole system and writes them as `fan_in_rank` in `correspondence.json`, so every
   federate uses the same order;
3. for one publisher, publication order.

Two publishers whose timers fire at the same tags are therefore delivered alternately,
`a0 b0 a1 b1 ...`, in every run, where stock ROS 2 delivers them in arrival order. A
delivery out of this order is counted as `order_violations` and fails the run with exit
code 3.

rcllf detects a missing message per publisher:

- Each publish gets its cutoff on its own publisher's edge, from its own publish time
  and its own edge's `maxwait_ms`.
- A missing message keeps its place in the group's order: the event callbacks run where
  its sample would have been delivered.
- `n_l` and `n_d` count the missing messages of the whole subscription, as ROS 2
  reports lost messages per subscription. The `missing_hook` trace record names the
  publisher's edge (`edge`), its writer (`gid`) and the publish number (`ordinal`).
- A lost sample holds the group's delivery until its cutoff. The samples behind it in
  the order wait in wall-clock time, and their logical times do not change.

The group delivers only the samples of its members. A writer outside the system, for
example `ros2 topic pub`, is `UNRESOLVED` in the trace: rcllf counts its samples and
keeps them from the callback.

A group is admitted as a whole or not at all. When one member is refused, every member
stays legacy with `fan_in_member_refused`. A group also stays legacy for these reasons:

| Reason | Cause |
|---|---|
| `fan_in_release_mismatch` | The members' delays differ. For a group with `join: deferred`, the members' chained timeouts must be equal as well. |
| `fan_in_mixed_locality` | Some members cross federates and others do not. |
| `fan_in_self_loop` | A member is the subscribing node itself. |
| `fan_in_rebind` | A member is a lifecycle node that creates its publisher again. |
| `fan_in_shared_publisher` | A member node publishes the topic from two publisher objects. |
| `reader_depth_below_burst` | The reader depth cannot hold the members' bursts together. |
| `fan_in_bna_input` | The subscription feeds a BoundedNearestToAnchor synchronizer. Generation stops with [RCLLF-H003](../reference/diagnostic-codes.md#rcllf-h003). |

Under decentralized coordination the order holds only while every record arrives within
its STP window. A tardy record's missing dispatch can count as an order violation that
ends the run with exit code 3. No experiment covers this case.

## Feedback loops { #feedback-loops }

Admitted edges may form a loop across nodes, as long as the loop is not a causality
loop.

- **The rule.** A loop of zero-delay edges on which every subscription publishes onward
  into the loop at the tag it receives is a causality loop. `colcon lf-generate`
  refuses it with an error that names the loop's links. rcllf inserts no microstep of
  its own. You choose the delay that breaks the loop.
- **The fix.** Give one link a delay d > 0 with a
  [`connections:`](../reference/execution-yaml.md#per-connection-after-delays) entry.
- **What is admitted.** A loop on which one subscription only stores, or publishes only
  through reactions declared before it
  ([Reaction order at one tag](../reference/execution-yaml.md#reaction-order-at-one-tag)). A self
  edge, where one node publishes and subscribes the topic in one process.

A self edge that admission refuses stays legacy, without a logical delivery guarantee.
The reasons include `self_loop_split`, a subscription in another callback group than
its publishers, and `burst_unbounded`, a publisher without analyzed publish bounds.

Example: node A publishes `/x` from a timer, node B relays `/x` to `/y`, and A
subscribes to `/y` and publishes `/x` from that callback. Every link has d = 0, so the
loop is refused. With this entry, A's `/y` callback runs 1 ms later and the loop is
admitted:

```yaml
connections:
  /y:
    after_delay: "1 msec"
    reason: default
```

## Reader QoS { #reader-qos }

rcllf raises the queue depth of an admitted edge's reader to at least 8 and logs it at
startup (`reader depth 8, user 1`). A reader of depth 1 holds only the newest sample,
so a second publish at one tag could replace the first before it is taken.

- The depth is 8, or the edge's burst bound when that is larger (the `fusion_example`
  ApproximateTime edge gets 9), or the `reader_depth` set in `execution.yaml`.
- Legacy edges, KEEP_ALL readers and readers that already have that depth keep your
  QoS.
- An admitted reader that still holds fewer samples, for example one created on a node
  built outside the generated program, refuses startup. The log line names the node,
  the topic and the depth.

On an edge between federates, the reader becomes BEST_EFFORT and startup logs
`reader best effort, user reliable`. A RELIABLE reader would hold back every later
sample behind a lost one, which stalls the federation. rcllf detects the loss through
its own record on the federation link. An edge inside one federate keeps your
reliability. A cross-federate reader that rcllf could not change refuses startup.
[`RCLLF_ADMITTED_READER_RELIABLE=1`](../reference/environment-variables.md#rcllf_admitted_reader_reliable)
keeps your reliability, for comparison runs only.

At startup [RCLLF-H001](../reference/diagnostic-codes.md#rcllf-h001) and
[RCLLF-H002](../reference/diagnostic-codes.md#rcllf-h002) are checked again on the
effective QoS of the reader of every admitted and legacy edge. Every other
subscription, such as an input from outside the analyzed graph, gets RCLLF-H001 at
startup by its own reaction, so twin subscriptions on one topic are judged apart.

A subscription or publisher whose reliability the analysis did not see logs
[RCLLF-H000](../reference/diagnostic-codes.md#rcllf-h000) at startup with the effective
value. Two kinds of publisher keep only the static RCLLF-H000:

- a publisher whose topic is computed at run time;
- a user publisher with the message type of a publisher the node creates for itself on
  the same topic (`/rosout`, `/parameter_events`, the `transition_event` topic of a
  lifecycle node, and the `_action/feedback` and `_action/status` topics of an action
  server).

## Lifecycle nodes { #lifecycle-nodes }

Edges of lifecycle nodes are admitted too. rcllf binds every publisher the node creates
on the edge's topic, including one made in `on_configure` or made again after a
cleanup. A later publisher that is not VOLATILE ends the run with exit code 1.

??? note "A lifecycle node that creates a subscription again"

    A subscription that a lifecycle callback creates again is bound when it is created
    and must pass the startup checks again. Samples still open for the old reader end
    `READER_REPLACED`.

    - The new reader is admitted once the old one is released. The usual
      `sub_ = create_subscription(...)` in `on_configure` does this, and the new reader
      takes over at the next tag.
    - When rcllf cannot tell which subscription the new reader replaces, it refuses the
      new reader with `rebind_identity`, and the reconcile line reports the run as not
      reconciled. This happens when the old reader still lives at a later tag, when two
      new readers wait at once, or when the node holds more subscriptions on the topic
      than the analysis found. A reader created outside an LF reaction after the start
      is refused with `rebind_untagged`.

    DDS matches a new reader to the writer some time after the reader is created. A
    publish in between reaches only the old reader. Such samples end `LOST` or
    `TIMED_OUT`. When the old reader took a copy, they are also counted as
    `lost_discovery_gap`.

## Connections outside the guarantee { #limits }

- **Legacy edges.** The value a callback sees depends on wall-clock arrival
  ([Legacy edges](#stale-or-no-message)).
- **Services and actions.** Requests, responses, goals and feedback travel on their own
  connections, outside publication correspondence.
- **Messages from outside the system.** A bag, `ros2 topic pub` or a sensor driver
  publishes outside the generated program, where rcllf cannot count the publishes.
  Declare such topics as [external topics](../guides/external-topics.md). Each of their
  messages gets a logical time from its arrival or from its `header.stamp`.

## Legacy edges: stale or no message { #stale-or-no-message }

A legacy edge carries no expectation. The startup log and `correspondence.json` in the
generated package list the legacy edges with their reasons.

**Symptom.** A subscriber callback runs with data older than what the publisher just
produced, or does not run at a tick where the publisher published. A receiver that runs
behind the sender in wall time can take a later sample at an earlier tag, and a sender
that runs behind the receiver can leave an earlier sample in the reader.

**Cause.** On a legacy edge, DDS carries the message, and the LF connection carries a
count of the publishes rcllf saw in the publishing reaction. For the test fixture
`take_skip_fixture`, the generated reactor contains:

```lf
reaction(t_timer_callback) rcllf_bound -> take {=
    ros2_lf_invoke_timer(self, RID_TakeWriterNode_timer_callback);
    { int n = ros2_lf_topic_sent(RID_TakeWriterNode_timer_callback, "take"); if (n > 0) { ... lf_set(take, rcllf_c); } }
=}
...
take_writer.take -> take_reader.take after 0
```

When the subscriber's reaction fires, it takes the message from its DDS reader. LF
fixes the order of your callbacks, and DDS decides when the message arrives. The
connection makes LF run the publishing reaction first, whatever the order of the
reactions in the file. An `after` delay moves the take to a later logical time, and LF
waits for wall-clock time to reach that time before it runs the take, so the delay
gives the sample that much time to arrive. `after 0`, the default, gives none.

When the take finds no sample, the subscription's *take mode* decides. A take whose
trigger counted a publish waits up to `maxwait_ms` (100 ms by default) in both modes. A
take with an unknown count gives up at once in `skip` mode and waits in `block` mode.
The count is unknown when the program was generated with `RCLLF_COUNT_PUBLISHES=0` or
when the publish happened outside any reaction. A sample that misses its take is never
delivered later. It is dropped when it arrives and counted in `late_dropped`.

| Case | What rcllf does | What you see |
|---|---|---|
| A sample arrives within `maxwait_ms` of its take | The take waits and delivers it at its own tag. | `sub_waited`, `waited` |
| A sample arrives after its take gave up | The take skips. The late sample is dropped when it arrives. | `sub_skipped`, `late_dropped`, the WARNs `no sample for a trigger` and `dropped a late sample` once |
| The sample is lost in transit | Its take skips. Nothing else is dropped or delayed. | `sub_skipped` |
| A sample is published outside any reaction and not claimed | It is delivered at the next take, in addition to that tag's own samples. | `untagged`, the WARN `published outside any reaction` once |

To announce a publish from a thread of your own, call `ros2_lf_claim_publish` inside the
callback. Or generate with `RCLLF_COUNT_PUBLISHES=0`. Then each callback run counts as
one publish, and late samples are no longer dropped by tag. rcllf keeps the last 4096
records per topic.

**Between federates** the same rule applies. The link between two federates carries the
publish count together with the publisher's records for the topic, the newest 32 since
the link's last message. The receiver replays them before the take, so a late sample is
dropped and reported exactly once. All publisher nodes of one topic must be in one
federate. The generator refuses publisher nodes of one topic in two federates and names
the topic and the publishers (`cross-federate take link on topic ...`).

A link falls back to counting only, with a startup WARN that names the edge, when one
of these holds:

- The link lost records (`the writer's tag log events did not all arrive`).
- The publisher's process restarted (`the writer's tag log session changed`).
- The publisher has more than 16 publishers of the topic.
- The program was generated with `RCLLF_COUNT_PUBLISHES=0`.
- The analysis cannot prove the publisher's publisher count, for example for a dynamic
  topic name or a publisher created outside the constructor or under a condition.

With counting only, a late sample that is alone at the next take is delivered one tag
late (WARN `cannot be told from an on-time one`). A sample still held at shutdown is
counted as `unsettled=` in the `ros2_lf_take_stats` line.

**Fixes, in order of preference:**

1. **Get the edge admitted.** On an admitted edge the callback always gets the sample
   its publish produced. The reason the edge stayed legacy is in the startup log, and
   [When an edge is admitted](#when-it-applies) says what to change.
2. **Give the take more time.** Set an `after` delay above your transport's delivery
   time. For one link use `after_delay_ns` in `system.json`. For all links use
   `colcon lf-generate --after-delay "5 msec"` or
   [`defaults.after_delay`](../reference/execution-yaml.md#the-after-delay-default) in
   `execution.yaml`. The per-link value wins over the flag, and the flag wins over
   `execution.yaml`. To check what was generated, run
   `grep " after " lf-analysis/<pkg>/<stem>/lf/<Stem>.lf`. It prints
   `take_writer.take -> take_reader.take after 5 msec` with the flag and `after 0`
   without it.
3. **Make the misses visible.** The program prints `ros2_lf_take_stats` periodically and
   at shutdown:

    ```text
    ros2_lf_take_stats: reason=shutdown mode=per-sub timeout_ms=per-sub sub_first_try=35 sub_skipped=0 sub_waited=0 wait_total_us=0 wait_max_us=0 wait_timeouts=0
    ```

    `sub_skipped` counts takes that found nothing. `sub_waited` counts takes that waited
    and got the sample. One skip at startup can happen, because the first tick can come
    before DDS discovery. A skip rate that follows your publish rate is the symptom.
    `late_dropped`, `untagged` and `reader_lost` are printed only when they are not
    zero. `reader_lost` counts samples that a KeepLast reader replaced before a take, or
    that a best-effort reader lost on the wire. Raise the reader's depth to the burst
    size. A non-zero `poll_timeouts` counts takes that waited the whole `maxwait_ms` for
    a sample that never came.
4. **Tolerate jitter with `maxwait_ms`.** Raise it per subscription in `execution.yaml`,
   below the connection's `after` delay. `take_mode: block` extends the wait to takes
   whose count is unknown. Both only delay the decision to skip. Read
   [`block` and physical timing](../reference/execution-yaml.md#the-block-timing-footgun) first.
