# Publication Correspondence

Publication correspondence fixes which message a subscriber's callback receives. On an
admitted edge, each publish produces exactly one run of the subscriber's callback, and
that run receives exactly the message the publish produced, in every run of the
program.

Three words carry this guarantee:

- An *edge* is one publisher-to-subscriber connection on a topic.
- An *admitted edge* is an edge whose publisher meets the two conditions in
  [When it applies](#when-it-applies). rcllf delivers to its subscriber exactly the
  message that each publish produced.
- A *sample* is one message as the subscriber's DDS reader holds it.

An edge that does not meet the conditions is a *legacy edge*. Its callback takes the
sample that the DDS reader holds when the callback runs, which is how a stock ROS 2
executor delivers every edge. Which sample that is, and how many there are, depends on
DDS timing.

## What it guarantees

For an admitted edge with an `after` delay d (0 by default):

- The subscriber's callback runs once per publish. Zero publishes give zero runs.
  Three publishes in one callback give three runs at one logical time, in publication
  order.
- Each run receives the sample that its publish produced. rcllf matches them by the
  publisher and the publish's sequence number.
- A publish at logical time t is delivered at t + d. With d = 0 on an edge inside one
  process, that is the publication's own tag. On an edge between two
  [federates](federation.md), and on an edge from a node to itself, it is the next
  microstep.
- Each run ends with an [outcome](#outcomes): `MATCHED` when the sample was delivered,
  or a missing outcome when it did not arrive in time.
- When the program stops, it prints one summary line per process, the *reconcile*
  line. It counts how many publishes each edge expected and how each one ended.

## Outcomes

Each publish on an admitted edge ends with exactly one outcome. The reconcile line and
the trace use these names:

| Outcome | Meaning | Missing? |
|---|---|---|
| `MATCHED` | The callback ran with the published sample. | no |
| `TIMED_OUT` | The subscriber waited until the [cutoff](missing-messages.md#between-processes-the-cutoff), the latest time at which a sample still counts, and the sample did not arrive. | yes |
| `NOT_READY` | The subscriber ran after the cutoff had already passed, and the sample was not there. | yes |
| `LOST` | rcllf knows the sample cannot arrive, for example because the publish did not reach the reader inside one process. | yes |
| `OVERFLOW` | The subscriber's buffer for this edge was full, so the sample was dropped. | yes |
| `EPOCH_CLOSE` | The program stopped before the sample was delivered. | no |
| `SCHEDULE_REFUSED` | The delivery would have fallen after the stop tag, so LF did not queue it. | no |
| `READER_REPLACED` | A lifecycle node replaced the subscription before the sample was taken. | no |

For a missing outcome, rcllf runs the subscription's event callbacks in place of the
subscription callback, as described in
[What the node sees](missing-messages.md#what-the-node-sees). The trace stores each
outcome as a number; the [Semantic Trace Schema](../reference/trace-schema.md#codes)
lists every code, including those that occur only in the trace.

## When it applies

`colcon lf-generate` decides for each edge whether it is admitted and writes the result
to `correspondence.json` in the generated package. An edge is admitted when both of
these hold:

1. The publish comes from a timer or subscription callback.
2. The generator knows how many messages that callback publishes at most per run, the
   *burst bound*. The analyzer proves the bound from the code where it can. Where it
   cannot, you declare it with a key such as `max_publishes_per_invocation`
   ([Keys for publication correspondence](execution-config.md#correspondence-bounds)).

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

With [decentralized coordination](federation.md#coordination-mode), two further edges
stay legacy: a cross-federate edge with `after 1 nsec`, and an edge that feeds a
[BoundedNearestToAnchor synchronizer](bna-synchronizer.md) over a federation link.

To make every legacy edge an error, set `require_admitted: true` in `execution.yaml`.
`colcon lf-generate` then stops and names each legacy edge with its reason.

At startup, the program checks the transport of every admitted edge. It exits with
code 1, before the first tag, when one of these holds:

- The ROS middleware is not `rmw_fastrtps_cpp`.
- The publication mode is not synchronous.
- A Fast DDS XML profile is configured.
- Intra-process communication is on.
- An endpoint of the edge is not VOLATILE.

An admitted edge therefore either runs with its guarantee or does not run; it never
falls back to the legacy behaviour.

## Connections outside the guarantee { #limits }

- **Legacy edges.** The callback takes the sample that the reader holds when it runs,
  so the value it sees depends on wall-clock arrival.
  [Stale or no message](missing-messages.md#stale-or-no-message) describes what the
  callback sees then and how to fix it.
- **Services and actions.** Requests, responses, goals and feedback travel on their own
  connections, outside publication correspondence.
- **Messages from outside the system.** A bag, `ros2 topic pub` or a sensor driver
  publishes outside the generated program, where rcllf cannot count the publishes.
  Declare such topics as [external topics](external-topics.md); each of their messages
  gets a logical time from its arrival or from its `header.stamp`.

## How you see it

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

The first line says that the edge is inside one process. Such an edge is decided when
the publish returns: the sample is in the subscriber's reader, or it is `LOST`. The
second line gives the edge's
[bounds](execution-config.md#correspondence-bounds):

- `d` is the `after` delay.
- `T` is the edge's `maxwait_ms`, here the default 100 ms. On an edge between
  processes it sets the cutoff. On this edge it only sizes `L` and `retain`.
- `L` is the worker lag bound: how far wall-clock time may run ahead of the drain's
  logical time before the run fails.
- `B` is the burst bound.
- `retain` and `carrier` are the buffer sizes rcllf derived from these bounds.

When you stop the program with Ctrl+C, the reconcile line reports each edge:

```text
[ros2_lf_binding.corr]: rcllf corr: {"event":"reconcile",...,"edges":[{"edge":0,"delay_ns":0,"timeout_ns":100000000,"expectations":15,"outcomes":{"MATCHED":15},...,"missing_total":0,...}],...,"missing_total":0,"reconciled":true}
```

The edge expected 15 publishes, and all 15 ended `MATCHED`. `"reconciled":true` means
every expected publish ended with exactly one outcome.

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

## Several publishers into one subscription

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
missing message keeps its place in the order: its
[event callbacks](missing-messages.md#several-publishers-into-one-subscription) run
where its sample would have been delivered. A delivery out of this order is counted as
`order_violations` and fails the run with exit code 3.

The group delivers only the samples of its members. A writer outside the system, for
example `ros2 topic pub`, is `UNRESOLVED` in the trace: rcllf counts its samples and
keeps them from the callback.

A group is admitted as a whole or not at all. When one member is refused, every member
stays legacy with `fan_in_member_refused`. A group also stays legacy for these reasons:

| Reason | Cause |
|---|---|
| `fan_in_release_mismatch` | The members' delays differ. |
| `fan_in_mixed_locality` | Some members cross federates and others do not. |
| `fan_in_self_loop` | A member is the subscribing node itself. |
| `fan_in_rebind` | A member is a lifecycle node that creates its publisher again. |
| `fan_in_shared_publisher` | A member node publishes the topic from two publisher objects. |
| `reader_depth_below_burst` | The reader depth cannot hold the members' bursts together. |
| `fan_in_bna_input` | The subscription feeds a BoundedNearestToAnchor synchronizer. Generation stops with [RCLLF-H003](../reference/diagnostic-codes.md#rcllf-h003). |

## Feedback loops

Admitted edges may form a loop across nodes, as long as the loop is not a causality
loop.

- **The rule.** A loop of zero-delay edges on which every subscription publishes onward
  into the loop at the tag it receives is a causality loop. `colcon lf-generate`
  refuses it with an error that names the loop's links. rcllf inserts no microstep of
  its own; the delay that breaks the loop is yours to choose.
- **The fix.** Give one link a delay d > 0 with a
  [`connections:`](execution-config.md#per-connection-after-delays) entry.
- **What is admitted.** A loop on which one subscription only stores, or publishes only
  through reactions declared before it
  ([Reaction order at one tag](execution-config.md#reaction-order-at-one-tag)). A self
  edge, where one node publishes and subscribes the topic in one process.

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

## Reader QoS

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

## Lifecycle nodes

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
    `TIMED_OUT`; when the old reader took a copy, they are also counted as
    `lost_discovery_gap`.

## Next steps

- [Missing Messages](missing-messages.md): what the callbacks see when a sample does not
  arrive in time.
- [External Topics](external-topics.md): topics whose publisher is outside the
  converted system.
- [Support Matrix](support-matrix.md): the evaluated scope of publication
  correspondence.
