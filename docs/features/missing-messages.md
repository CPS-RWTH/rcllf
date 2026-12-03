# Missing Messages

On an [admitted edge](correspondence.md), every publish creates an expectation: the
subscriber's callback runs with exactly that sample at its *release tag*, the
publication's tag plus the edge's `after` delay d. A message is *missing* when its
sample is not there in time for that run. rcllf then runs the node's event callbacks at
the release tag and reports the missing message in the log and the trace.

"In time" has two rules: an edge inside one process is decided when the publish
returns, and an edge between processes has a cutoff. A legacy edge carries no
expectation, so there a callback can run with an old message or not run at all
([Stale or no message](#stale-or-no-message)).

## Inside one process: present or the run fails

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
than the [worker lag bound](execution-config.md#correspondence-bounds)
`max_worker_lag_ms`, the run ends with `worker_lag_exceeded` and exit code 3.

## Between processes: the cutoff

A sample that travels between two federates can arrive late. Each publication on such
an edge gets a *cutoff*, the latest time at which its sample still counts. It is
computed when the message is published:

```
cutoff = t + max(0, d) + T + eps
```

- t is the publication's logical time.
- d is the edge's [`after` delay](execution-config.md#per-connection-after-delays).
- T is the subscription's `maxwait_ms`, 100 ms by default.
- eps is the bound on the clock offset between the two hosts. It is 0 between
  federates on one host. Between hosts it is the value of
  [`ROS2_LF_XFED_CLOCK_BOUND_NS`](../reference/environment-variables.md#ros2_lf_xfed_clock_bound_ns).

The time that counts is the moment the subscriber's reader took the sample in, on the
subscriber's own clock: it must lie strictly before the cutoff. The moment the worker
thread processes the sample, and the moment the publisher's record arrives, play no
part.

A sample that misses its cutoff stays away from the subscription callback. The run at
the release tag ends with one of the missing outcomes `TIMED_OUT`, `LOST`, `NOT_READY`
or `OVERFLOW` ([Outcomes](correspondence.md#outcomes)). Which of the four appears can
depend on wall-clock timing. What the node sees is the same for all four.

While the subscriber waits for a sample, its logical time stays where it is, and every
later tag of the program waits too, because LF runs the reactions of one tag before the
next tag. A loss on a cross-federate edge is therefore detected at its cutoff. The wait
costs latency, and in exchange a sample that arrived in time is never reported
missing.

### Counting the cutoff from the tag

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

## What the node sees

At the release tag of the missing message, in the reaction that would have run the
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

rcllf calls these callbacks for two events in logical time: a missing message, and a
[silent deadline window](#a-producer-that-falls-silent). Under stock ROS 2, DDS raises
deadline and sample-lost events in wall-clock time and an executor runs the callbacks.
Under rcllf no node is added to an executor, so these DDS events reach no callback. A
`.deadline(p)` in the QoS sets the length of the silent window; `maxwait_ms` stays as
configured.

## What the log says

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
| `reconciled` | Every expected message was accounted for, as delivered or as reported missing. The exit code and the `run_end.reconciled` trace field carry the same verdict. |
| `missing_total` | The missing messages of all edges (`NOT_READY`, `TIMED_OUT`, `LOST`, `OVERFLOW`). |

A run can be reconciled and still have missing messages. `"reconciled": true` beside
`"missing_total": 3` means that rcllf knows exactly which three went missing. A tool
that tests for "no fault" checks both fields.

## Several publishers into one subscription

When several nodes publish on the topic of one subscription, their admitted edges form
one [fan-in group](correspondence.md#several-publishers-into-one-subscription) with one
delivery order. rcllf detects a missing message per publisher:

- Each publish gets its cutoff on its own publisher's edge, from its own publish time
  and its own edge's `maxwait_ms`.
- A missing message keeps its place in the group's order: the event callbacks run where
  its sample would have been delivered.
- `n_l` and `n_d` count the missing messages of the whole subscription, as ROS 2
  reports lost messages per subscription. The `missing_hook` trace record names the
  publisher's edge (`edge`), its writer (`gid`) and the publish number (`ordinal`).
- A lost sample holds the group's delivery until its cutoff. The samples behind it in
  the order wait in wall-clock time, and their logical times do not change.

## A producer that falls silent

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

## Stale or no message { #stale-or-no-message }

A legacy edge is an edge that does not meet the conditions in
[When it applies](correspondence.md#when-it-applies). The startup log and
`correspondence.json` in the generated package list the legacy edges with their
reasons.

**Symptom.** A subscriber callback runs with data older than what the publisher just
produced, or does not run at a tick where the publisher published.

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
reactions in the file. An `after` delay moves the take
to a later logical time, and LF waits for wall-clock time to reach that time before it
runs the take, so the delay gives the sample that much time to arrive. `after 0`, the
default, gives none.

When the take finds no sample, the subscription's *take mode* decides: `skip` gives up
at once on a message whose count rcllf does not know, and `block` waits. In both modes,
a take whose trigger counted a publish waits up to `maxwait_ms` (100 ms by default). A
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
callback. Or generate with `RCLLF_COUNT_PUBLISHES=0`; then each callback run counts as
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
   [When it applies](correspondence.md#when-it-applies) says what to change.
2. **Give the take more time.** Set an `after` delay above your transport's delivery
   time. For one link use `after_delay_ns` in `system.json`. For all links use
   `colcon lf-generate --after-delay "5 msec"` or
   [`defaults.after_delay`](execution-config.md#the-after-delay-default) in
   `execution.yaml`. The
   per-link value wins over the flag, and the flag wins over `execution.yaml`. To check
   what was generated, run `grep " after " lf-analysis/<pkg>/<stem>/lf/<Stem>.lf`. It
   prints `take_writer.take -> take_reader.take after 5 msec` with the flag and
   `after 0` without it.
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
    that a best-effort reader lost on the wire; raise the reader's depth to the burst
    size. A non-zero `poll_timeouts` counts takes that waited the whole `maxwait_ms` for
    a sample that never came.
4. **Tolerate jitter with `maxwait_ms`.** Raise it per subscription in `execution.yaml`,
   below the connection's `after` delay. `take_mode: block` extends the wait to takes
   whose count is unknown. Both only delay the decision to skip. Read
   [`block` and physical timing](execution-config.md#the-block-timing-footgun) first.

## Trace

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

## Next steps

- [External Topics](external-topics.md): topics whose publisher is outside the
  converted system, where no publish can be counted.
- [Run as Several Processes (Federation)](federation.md): where the cutoff applies.
