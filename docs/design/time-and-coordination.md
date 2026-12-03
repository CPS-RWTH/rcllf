# Time, Order and Guarantees

rcllf guarantees that two runs of a generated program that receive the same inputs give
the same outputs in the same order. The guarantee rests on logical time, on the
declared delay of each connection and on the coordination of logical time across one or
several processes. It covers a defined set of inputs and has eight
[known gaps](#known-gaps).

## Logical time and tags { #logical-time-and-tags }

Logical time is a timestamp that the program computes instead of reading it from a
clock. Every reactor of an LF program sees the same logical time. The scheduler
advances it from one event to the next, and it does not advance while a reaction runs.

A tag is a pair of a logical time and a microstep. The tags order all events of the
program. Two events at the same logical time with different microsteps are still
ordered. Reactions that are due at the same tag run in a fixed order. Inside one
reactor this is the order in which the reactions are declared. Across reactors a
reaction that reads what another one writes runs after it. This model and the
determinism argument built on it are the reactor model of Lohstroh et al. [1].

Tags exist only where events exist [8]. A program with a 10 ms timer does no work
between two ticks of the timer.

**Physical time** is the time that a clock of the machine shows, also called wall-clock
time. In a normal run the scheduler processes a tag once physical time has reached the
logical time of that tag. A tag can be processed later than that, for example when an
earlier callback ran long. [Fast mode](../features/fast-mode.md) drops the wait.

## `Clock::now()` after conversion { #clocknow-after-conversion }

In a generated program LF sets the time of every node, a decision recorded with the
rejected alternative in [ADR 0001](adr/0001-lf-owns-time.md).

- Before each reaction the binding sets the ROS clock (`RCL_ROS_TIME`) of every node
  it constructs to the current tag. `Node::now()` returns the logical time of the
  running callback.
- Logical time does not advance while a callback runs. Two calls of `now()` in one
  callback return the same value, and so do calls in two callbacks at the same tag.
- `std::chrono::steady_clock` and an `RCL_STEADY_TIME` clock still return physical
  time. Use them to measure and to log, and never to decide what the node does.
- A ROS clock that the node creates itself does not follow logical time.

Each clock call and each sleep has its
[behavior after conversion and its fix](../guides/porting-guide.md#clocks) in the
porting guide. A node whose `now()` still returns wall-clock time shows the
[symptoms listed in Troubleshooting](../reference/troubleshooting.md#timer-fires-but-nodenow-returns-wall-time).

## What repeats between two runs { #three-kinds-of-determinism }

The word deterministic can mean three things: the order of callbacks, the message each
callback receives, and the timing. rcllf makes the first two repeatable. The timing
varies between runs as in stock ROS 2.

### The order of callbacks

The callbacks that are due at one tag run in an order that the generated program
fixes. Inside one node this is the order of declaration. Across nodes a callback that
receives a message runs after the callback that published it. Thread scheduling and
the order in which DDS delivers do not change this order.

The order holds in a program in one process and in a program split into several
processes under [centralized coordination](#regime-2-federated-centralized) by the RTI.

Callbacks of two reactors that no connection links, directly or through other
reactors, stay unordered against each other. They may run at the same time on
different worker threads, and no connection can observe in which order they ran. The
key [`workers: 1`](../features/execution-config.md#workers) runs them one after the
other.

### The message a callback receives

Every callback receives the same messages in every run when two conditions hold:

1. Both runs get the [same inputs](#the-determinism-claim) at the same tags.
2. No message is later than its [timeout](../features/missing-messages.md).

This holds for the messages on admitted edges, in one process and under centralized
coordination. The edges that rcllf does not admit, and the other inputs outside the
guarantee, are listed under [What the claim does not cover](#what-the-claim-does-not-cover).

### The timing { #not-the-timing }

The physical time at which a callback runs varies from run to run. It depends on OS
scheduling, on the load of the CPUs and on DDS delivery, as in stock ROS 2. rcllf
leaves speed and bounds on response time to the scheduler, the subject of
[real-time ROS 2 work](design-principles.md#relation-to-real-time-ros-2-work).

## Publication correspondence { #publication-correspondence-topic-edges }

On an [admitted edge](../features/correspondence.md) the subscriber's callback runs
once for each publish, with exactly
the message that this publish produced, at the tag of the publish plus the delay of
the connection. The generated program counts every publish and sends the count to the
subscriber over an LF connection. The subscriber then pairs each counted publish with
the message that DDS delivered. At the end of the run a summary line states whether
every publish was delivered exactly once.

On an edge that rcllf does not admit, because a publish on it breaks one of the
[conditions for admission](../features/correspondence.md#when-it-applies), the callback
takes the message that DDS has delivered by the time the callback runs. The message it
sees therefore depends on physical arrival times. A subscriber that runs behind its
publisher can take a message that was published for a later tag. A subscriber that
runs ahead can miss the message of its own tag and read it one callback later.

### Several publishers into one subscription

Several admitted edges into one subscription form a
[fan-in group](../features/correspondence.md#several-publishers-into-one-subscription).
The group delivers in one fixed order. Messages are ordered first by the tag at which they are released
(the tag of the publish plus the delay), then by the rank of the publisher, then by
the order of publication. The rank is the alphabetical position of the publisher's LF
instance name. Two publishers whose timers tick at the same tags are therefore
delivered `a0 b0 a1 b1 ...` in every run. Stock ROS 2 delivers them in the order of
arrival. rcllf detects a
[missing message of the group](../features/missing-messages.md#several-publishers-into-one-subscription)
per publisher, against the cutoff of that publisher's own edge.

## The claim { #the-determinism-claim }

A **claim** is a statement rcllf makes about a run, with the conditions under which it
holds. rcllf makes one claim about repeatability.

> **Two runs of the same generated program that receive the same input timeline, and
> in which every message of that timeline arrives within its timeout, give the same
> outputs in the same order.**

The claim applies to programs built from the features that the
[Support Matrix](../features/support-matrix.md) lists as supported.

The input timeline consists of three kinds of input.

- The timers. Their tags follow from the program.
- The messages on admitted edges. Each one is tied to the publish that produced it.
- The messages of external topics that are anchored at their stamp. An
  [external topic](../features/external-topics.md) is a topic whose publisher runs
  outside the generated program. With `anchor: stamp` the tag of a message is its
  `header.stamp` relative to the start of the run. Two runs have the same timeline
  when they get the same messages with the same relative stamps, whenever each message
  arrives within its timeout.

### What the claim does not cover

These inputs are outside the timeline. Two runs can differ in them even when no
message is late.

- An external topic that is anchored at its arrival, which is the default for an
  `external_topics` entry. The tag of a message is the physical time at which it was
  taken, so two runs with the same messages see different tags.
- An edge that is not admitted. Its callback takes the message that DDS holds when
  the callback runs.
- Other input from outside the generated program. This includes clients and servers
  outside it, lifecycle transitions made from outside, and every physical action. A
  **physical action** is an LF event whose tag comes from the wall clock when it is
  scheduled. rcllf uses it for input from outside the program.
- Clocks that the application reads itself, such as `steady_clock` or a clock the
  node creates.

Actions show the border. Feedback and result of an action run at repeatable tags when
client and server are both inside the generated program and the server sends from
callbacks that LF reactions run, as in [Example 5: Actions](../examples/action-example.md).
A server whose only clients are outside the program takes their goals through a
physical action, so its tags follow the arrival of the goals.

### Why the claim names the input timeline { #cross-tag-coupling }

A node keeps its member variables from one tag to the next. A callback at tag `T`
writes them and a callback at a later tag reads them. An input that enters at another
tag therefore changes the sequence of states the program goes through, and with it the
outputs.

A sensor message on an arrival-anchored topic that arrives 200 µs later can get the
next tag instead of this one. Each tag is still processed in a fixed order. The
outputs can differ all the same. No coordination regime removes this. rcllf removes
the other source of variation, which is thread scheduling. Two runs with the same
input timeline no longer differ because a thread ran earlier or later. In stock ROS 2
both sources act at once, and a trace does not tell them apart.

### A late message is reported

A message of the input timeline that arrives later than its
[timeout](../features/missing-messages.md), which depends on the kind of edge, counts
as lost. The run reports the loss, so the difference it causes shows in the log. A
stamp-anchored message that rcllf refuses as `late`, `overrun`, `collision` or
`after_stop` is such a report.

For a rerun, rcllf records the inputs, not the outcomes: it records the messages of
stamp-anchored external topics with their tags and
[feeds them to a later run](../features/external-topics.md#record-and-replay).

### A take that gives up { #take-policy-at-the-boundary }

A subscription on an edge that is not admitted reads its message from DDS when its
callback is due. This read is the take. The message may not have arrived yet. The
[take mode](../features/execution-config.md#take_mode-and-maxwait_ms) of the
subscription decides whether the take waits (`block`) or gives up at once
(`skip`). Two statements about the take belong to the guarantee.

- A take that gives up is a lost message under the claim, and the run reports it. A
  run without such a report must give the same outputs as every other run without
  one.
- The take mode works the same way in one process and under centralized coordination.
  It never changes the tag at which a callback runs.

On an admitted edge rcllf knows which message belongs to the callback. Inside one process
the message is already there when the publish returns. Between two federates the
subscriber waits up to the timeout of the edge and then reports the message as
missing. A subscription on an external topic runs when its message arrives and needs
no take.

### Known gaps { #known-gaps }

This list names every known place where rcllf falls short of the claim: where a run
without a loss report can still differ, where a late message goes unreported, or where
a run reports a loss although no message was late.

1. **A message that is still on its way is read one callback late, without a
   warning.** This affects an edge that is not admitted when rcllf does not know how
   many messages the publishing callback sends and the take mode is `skip`. The take
   does not wait. The message is not seen at that tag and is read at a later
   callback. Only the counter `skipped` in `take_stats` shows it. Within one process
   Fast DDS delivers inside the publish call, so only a link between federates is
   exposed.
2. **A late message can be accepted without a report.** On an edge that is not
   admitted the take measures its timeout from the moment it runs. A worker thread
   that runs its take late accepts a message that arrived later than the tag plus the
   timeout. When rcllf knows the number of publishes, the take still gets the counted
   message, so the value does not change. The lateness is not reported.
3. **A message that is replaced in the DDS queue before the first take is lost
   silently.** The first message taken from a publisher only sets the sequence number
   from which rcllf counts. DDS raises no event when a KeepLast queue replaces a
   message.
4. **An arrival-anchored external topic follows the wall clock.** Its subscription
   runs when a message arrives, so its tags follow physical arrival. Such a topic is
   outside the claim. A stamp-anchored external topic is inside it.
5. **After a reported loss, a difference can last longer than the lost message.** On
   a link that is not admitted, a single late message may be delivered one tag late
   after a reported miss. With several publishers the dropped message may belong to
   another publisher. The run carries the loss report.
6. **Application code that waits for discovery starts at a tag that depends on the
   wall clock.** The simulator of `brake_fusion` holds its first step until its
   subscribers are there. Two runs without a lost message can then differ. Only the
   node's own start event shows it. `brake_fusion` logs a `start` event with the
   number of ticks it held.
7. **A loss can be reported although the message arrived in time.** On an edge
   between federates, a worker thread that lags its tag by more than the delay plus
   the timeout looks for the message after the cutoff and reports it missing. The key
   `max_worker_lag_ms` sizes the timeout for this.
8. **Decentralized coordination and physical actions were not audited against the
   claim.**

## What an `after` delay means { #why-after-delays-are-a-let-style-contract-not-a-latency-measurement }

Every connection between two nodes has a declared delay d. The default is 0. You set
another value with `--after-delay` or in `execution.yaml`
([The after delay default](../features/execution-config.md#the-after-delay-default)).
A message that the publishing callback sends at tag `T` reaches the receiving callback
at tag `T + d` in every run, however long the transport took.

Where rcllf applies d depends on the connection.

- A service and a topic edge that is not admitted are an LF connection with an `after`
  delay. The same holds for the goal request and the goal response of an action. The
  result, feedback and cancel connections of an action use a fixed `after 1 msec`.
  This line is from the program generated for `service_example`:

    ```lf
    service_example_service_client.process_data_req -> service_example_service_server.process_data_req after 0
    ```

- An admitted topic edge is an LF connection without `after`. The subscriber applies
  d when it hands the message to the callback.

The declared value alone defines what the program does; rcllf measures nothing. A
measured distribution of DDS latency can guide the choice of d, for example so
that the message of an edge that is not admitted has arrived by the time its callback
runs.

A message that has not arrived when its callback is due ends as a
[take that gives up](#take-policy-at-the-boundary), and the run reports it.

## The three coordination regimes { #the-three-coordination-regimes }

A coordination regime is the mechanism that advances logical time consistently for
all reactors of a program. LF has three regimes, and rcllf generates all three. A
program in one process is the default. `--federate` splits the program into federates,
one process each, coordinated by the RTI (the LF run-time infrastructure process):
a centralized federation.
[`--coordination decentralized`](../features/federation.md#coordination-mode) generates
a decentralized federation.

| Regime | How messages travel | Can a message be tardy | Status in rcllf |
|---|---|---|---|
| 1. Unfederated, one process | event queue inside the process | no | Supported |
| 2. Federated, centralized | through the RTI | no | Supported with one process per node, experimental for other partitions |
| 3. Federated, decentralized | between the federates | yes | Experimental |

Federation without a qualifier means centralized federation.

### Regime 1 (Unfederated)

**Status: supported.** The whole pipeline is tested in this regime.

The program is one OS process with one LF scheduler. All reactors share one event
queue. The scheduler processes a tag as soon as the queue holds no earlier event.
With no coordinator and no network between reactors, every message of an LF connection
is there by its tag.

### Regime 2 (Federated, centralized)

**Status: supported with one process per node (`--federate per-node`). Experimental
for partitions per process, for a federation YAML of your own and for federations
across hosts.**

The program is split into federates, one OS process each. The RTI decides for every
federate when it may advance to its next tag. A federate waits at a tag until the RTI
grants the advance. The RTI grants it only when no earlier message can still come. A
federate therefore waits, and no message arrives after its tag was processed.

The RTI is the one point through which every advance goes, so when one federate
stalls, all others stall behind it, with the effects on operation described under
[Federation](../features/federation.md).

### Regime 3 (Federated, decentralized)

**Status: experimental.** The program builds and runs, and a late message shows up as
described here.

The RTI only starts the federation and coordinates its stop. Each federate decides on its own when it may process a tag. For this it uses a
**safe-to-process (STP) offset**. The STP offset says how far physical time must be
ahead of a tag before the federate processes that tag. A message can therefore arrive
after its tag was processed. Such a message is **tardy**. The program must supply a
tardy handler that says what happens to it. The handler that rcllf generates logs the
message.

LF offers this regime so that a federation can go on when one federate is slow or
cannot be reached. It gives up consistency for that. The literature calls this the
consistency-availability-latency (CAL) tradeoff. rcllf leaves out the availability
part: a stalled federate still stalls the whole federation, as under centralized
coordination.

Tardiness exists only in this regime. A take that gives up is a different event. It
happens in all regimes, and no handler delivers its message at a later tag.

## Relation to LET { #what-let-is }

Logical Execution Time (LET) comes from Giotto [2]. A LET task has a declared
interval. It reads its inputs at the start of the interval. Its outputs become visible
at the end of the interval, whenever the code ran inside the interval and however long
it took. Kirsch and Sokolova [3] describe what this gives. The time at which a value
becomes visible is fixed by the schedule, and so is the value that a reader sees. LET
is the usual answer to scheduling jitter in automotive multicore software [4].

The declared delay of an rcllf connection follows this idea. The value published at
tag `T` becomes visible to the receiver at tag `T + d` in every run. The connection
plays the part of the LET interval.

LF differs from LET: a reaction has no interval of its own and takes no logical time. Lee
and Lohstroh [5] show that LF's model of logical time generalizes LET. Reactions
compose without a designer who aligns task periods and offsets by hand. An interval
appears only where you declare a delay on a connection. Menard et al. put the
difference in these words: "In LET, logical time strictly matches physical time at
each task invocation and termination. In the reactor model, reactions are logically
instantaneous and thus compose without requiring explicit alignment." [6]

For distributed systems the LET line of work has system-level LET (SL-LET). It extends
LET with explicit time zones and with interconnect tasks that carry values between
the zones [7]. An LF federation answers the same question with one order of tags for
all federates, which the coordination enforces. A reader who knows SL-LET finds tags
where SL-LET has time zones.

## References

1. M. Lohstroh, C. Menard, S. Bateni, E. A. Lee. "Toward a Lingua Franca for
   Deterministic Concurrent Systems." *ACM Transactions on Embedded Computing Systems*
   20(4), 36:1 to 36:27, 2021. DOI 10.1145/3448128.
2. T. A. Henzinger, B. Horowitz, C. M. Kirsch. "Giotto: A Time-Triggered Language for
   Embedded Programming." *EMSOFT 2001*, pp. 166 to 184. DOI 10.1007/3-540-45449-7_12.
   Journal version: *Proceedings of the IEEE* 91(1), 84 to 99, 2003.
   DOI 10.1109/JPROC.2002.805825.
3. C. M. Kirsch, A. Sokolova. "The Logical Execution Time Paradigm." In *Advances in
   Real-Time Systems*, Springer, 2012, pp. 103 to 120.
4. A. Biondi, M. Di Natale. "Achieving Predictable Multicore Execution of Automotive
   Applications Using the LET Paradigm." *RTAS 2018*, pp. 240 to 250. See also AUTOSAR
   Classic Timing Extensions (LET added in CP R4.4, 2018+) for LET's standardization
   status.
5. E. A. Lee, M. Lohstroh. "Generalizing Logical Execution Time." In *Principles of
   Systems Design* (Henzinger Festschrift), Springer, 2022, pp. 160 to 181.
   DOI 10.1007/978-3-031-22337-2_8.
6. C. Menard, A. Goens, M. Lohstroh, J. Castrillon. "Achieving Determinism in Adaptive
   AUTOSAR." *DATE 2020*, pp. 822 to 827. arXiv:1912.01367.
7. K.-B. Gemlau, L. Köhler, R. Ernst, S. Quinton. "System-Level Logical Execution
   Time: Augmenting the Logical Execution Time Paradigm for Distributed Real-Time
   Automotive Software." *ACM Transactions on Cyber-Physical Systems* 5(2), 14:1 to 14:27,
   2021. DOI 10.1145/3381847.
8. S. A. Edwards, J. Hui. "The Sparse Synchronous Model." *FDL 2020*, pp. 1 to 8.
   DOI 10.1109/FDL50818.2020.9232938.
9. D. Casini, T. Blaß, I. Lütkebohle, B. B. Brandenburg. "Response-Time Analysis of
   ROS 2 Processing Chains Under Reservation-Based Scheduling." *ECRTS 2019*,
   6:1 to 6:23. DOI 10.4230/LIPIcs.ECRTS.2019.6.
10. H. Choi, Y. Xiang, H. Kim. "PiCAS: New Design of Priority-Driven Chain-Aware
    Scheduling for ROS 2." *RTAS 2021*, pp. 251 to 263. DOI 10.1109/RTAS52030.2021.00028.
11. Z. Wang, S. Liu, D. Ji, W. Yi. "Improving Real-Time Performance of Micro-ROS with
    Priority-Driven Chain-Aware Scheduling." *Electronics* 13(9):1658, 2024.
    DOI 10.3390/electronics13091658. (Open-access journal extension of "TIDE: a
    Timing-Deterministic and Efficient Executor for micro-ROS," iThings/GreenCom/
    CPSCom/SmartData/Cybermatics 2023, pp. 487 to 494. Cited here in the journal version
    because it is the openly available source for the mechanism.)
12. "A Survey of Real-Time Support, Analysis, and Advancements in ROS 2." *Dagstuhl
    LITES* 11(1), 2025.
    <https://drops.dagstuhl.de/entities/document/10.4230/LITES.11.1.1>
13. ROS 2 documentation, "About Executors."
    <https://docs.ros.org/en/jazzy/Concepts/Intermediate/About-Executors.html>
14. S. Bateni et al. "Risk and Mitigation of Nondeterminism in Distributed
    Cyber-Physical Systems." *MEMOCODE 2023*, pp. 1 to 11.

## Next

- [Architecture](architecture.md) shows how the generated program is built and what
  decides the order of callbacks at one tag.
- [How the Guarantees Are Checked](evidence.md) lists the checks behind the claim.
- [Publication Correspondence](../features/correspondence.md) and
  [Missing Messages](../features/missing-messages.md) describe the two features the
  claim rests on.
