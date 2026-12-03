# BoundedNearestToAnchor Synchronizer

`BoundedNearestToAnchor` (BNA) is a `message_filters` policy that rcllf ships in the
package `rcllf_message_filters`. It pairs each message of an *anchor* input with the
*candidate* message of a second input whose header stamp is nearest, within a window of
`delta`.

Choose BNA over `ApproximateTime` when you need a hard window and a decision for every
anchor message: a match, or a rejection with a reason. The cost is latency: a decision
waits until no later candidate can be nearer, about `delta` plus the lateness of the
inputs plus one input period. BNA forms its pairs by its own rules, which differ from
those of `ApproximateTime` in eight points
([Differences from ApproximateTime](#differences-from-approximatetime)).

!!! note "Status: experimental"
    BNA is generated and smoke-tested, and no evaluation run has measured it
    ([Support Matrix](support-matrix.md)). A node that uses it needs the
    `rcllf_message_filters` package to build, under rcllf and under stock ROS 2.

## Use it in a node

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

The parameters must be literals, so that the analyzer can read them. Each input topic
declares its `stamp_provenance` in `execution.yaml`, the source of its header stamps:
`lf_clock`, or `declared:<text>` for a source you describe in the text, such as a
sensor driver:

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
synchronizer, as a reminder that its results follow the rules below and not those of
`ApproximateTime`. A `message_filters` form that is neither this one nor a
[supported `ExactTime` or `ApproximateTime` synchronizer](message-filters.md#requirements)
is refused with [RCLLF-H003](../reference/diagnostic-codes.md#rcllf-h003).

## Parameters

| Parameter | Meaning |
|---|---|
| `delta` | The window. A candidate is a partner when its stamp is at most `delta` away from the anchor's stamp, bounds included. |
| `lateness0`, `lateness1` | How far behind its largest stamp an input may still deliver. An input's *watermark* is its largest stamp minus its lateness. |
| `capacity0`, `capacity1` | Messages kept per input. Evicting the oldest one rejects the anchors that could still have used it. |
| `retention` | How long a candidate waits for an anchor, from its admission. |
| `timeout` | How long an anchor waits for its decision, from its admission. |

## How BNA decides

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

## Lost messages and `max_stamp_lag`

When a message on an input is lost (its `message_lost` callback runs, see
[Missing Messages](missing-messages.md)), the policy learns of it. By default the
input's watermark stays where it is. An anchor that waited for the lost candidate then
waits for the next delivered candidate, or for its timeout.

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

## Try it

`packages/src/bna_example` has an anchor sensor, a candidate sensor and a BNA fusion
node. It drives every outcome from a fixed table of candidates. Its README derives the
expected outcomes by hand, for one process and for a federation with one federate per
node.

The package is outside the default build, so name it in
[`ENTRYPOINT_PACKAGES`](../reference/docker.md). The program runs until you stop it:

```bash
docker compose run --rm -e ENTRYPOINT_PACKAGES=bna_example dev bash -c \
  'colcon lf --package bna_example && ros2 lf launch bna_example bringup'
```

The terminal shows the [trace](#trace) lines, prefixed `RCLLF_BNA`. The first two are
the parameters and the admission of the first anchor:

```text
[Bringup-1] RCLLF_BNA {"ev":"params","sync":0,"epoch":10403944782035913331,"delta":20000000,"lateness":[0,30000000],"capacity":[4,4],"retention":350000000,"timeout":300000000}
[Bringup-1] RCLLF_BNA {"ev":"admit","sync":0,"input":0,"stamp":1795774719673914138,"key":"10403944782035913331:010f7fc4d402a11c0000000000003e03:1","tag":[1795774719673914138,0]}
```

`params` repeats the constructor's values in nanoseconds. `admit` records one message
entering the policy: `input` 0 is the anchor, `stamp` its header stamp, `tag` the
logical time and microstep at which it entered, and `key` names the message as
`<run epoch>:<writer>:<ordinal>`.

## What changes under rcllf

Decisions happen at fixed logical times, also when no message arrives. Under rcllf each
input is delivered like any admitted subscription, and the policy takes in a message
at that delivery's logical time. A generated reaction applies the timeout and retention
deadlines at their own logical times, including deadlines that no input message
reaches, such as the timeout of the last anchor. A missing message on an input still
runs the subscription's `deadline` and `message_lost` callbacks, each exactly once, and
the policy records a `missing` trace line for it.

The time bound is in logical time: each anchor is decided at its logical deadline. How
long that takes in wall-clock time is not bounded.

Under stock ROS 2 the same source uses the steady clock in place of logical time and
one timer thread for the deadlines. All calls into the policy, the timer's included,
run under one mutex. The rules are the same, but which messages meet depends on arrival
order, so a stock run is not reproducible.

## Federation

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

## Trace

Each record is one JSON line on stderr, prefixed `RCLLF_BNA`. The kinds are `params`,
`admit`, `missing`, `wake`, `decision`, `sample` and `close`. A message's key is
`<run epoch>:<writer>:<ordinal>`; the ordinal counts per writer. `lf_eval.bna` holds a
standalone oracle and a comparator. `bna_replay`, in `rcllf_message_filters`, replays
the input records of a trace through the C++ policy.

## Differences from ApproximateTime

1. One anchor input, not a symmetric pivot.
2. A hard window `delta`, bounds included.
3. Nearest to the anchor with a stated tie-break, not the smallest set span with an age
   penalty.
4. A decision waits until the watermarks prove it final, so latency grows by about
   `delta`, the lateness and one input period.
5. A timeout rejects the anchor. BNA never emits a partial or best-so-far set.
6. Evicting a message for capacity rejects the anchors that could have used it.
7. Every input message has one traced outcome.
8. Two inputs only.

## Next steps

- [tf2 Lookups](tf2.md): transforms in a converted node.
- [message_filters Synchronizers](message-filters.md): `ExactTime` and
  `ApproximateTime`.
