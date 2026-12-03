# Why rcllf

rcllf replaces the rclcpp executor with a scheduler generated from Lingua Franca (LF),
so that the callbacks of a ROS 2 system run in the same order and see the same data in
every run. The reasons for this choice decide when rcllf fits a system and when it
does not, what it costs in response time, and how it relates to real-time ROS 2 work.

## Why replace the executor

The rclcpp
[single-threaded executor](https://docs.ros.org/en/jazzy/Concepts/Intermediate/About-Executors.html)
works in rounds. In each round it first collects the timers and subscriptions that are
ready. It then runs all ready timers and one message per ready subscription, and
starts the next round. Which timers and subscriptions are ready at the start of a round
depends on DDS delivery, on OS scheduling and on the phase of the timers. Two runs with
the same inputs can therefore run the callbacks in a different order, and a callback
can see different data.

Executor tuning with priorities, callback groups or chain-aware scheduling bounds
when callbacks run. It does not fix the order of callbacks across nodes, or what each
callback sees. ROS 2 has no clock that orders the events of two nodes against each
other, so their callbacks can interleave differently in every run.

rcllf gives every node of a system the same logical time. The generated LF program
fixes the order of callbacks:

- Callbacks run in the order of their logical times.
- At one logical time, a callback that receives a message runs after the callback
  that published it.
- Two callbacks of one node that are due at the same logical time run in the order
  the generated program declares them.
- Callbacks of two nodes that exchange no messages stay unordered against each other,
  so they can run at the same time on different threads.

Thread scheduling and DDS delivery leave this order unchanged.

## When rcllf fits

- A bug shows up on one machine and not on another, and the cause is the order in
  which callbacks ran. rcllf removes that source of variation.
- Two runs with the same inputs must give the same outputs, for testing or for
  certification evidence.
- The nodes are written in C++ with rclcpp and create their timers, subscriptions and
  clients in the constructor or in a lifecycle hook, and they use the ROS 2 features
  that the [Support Matrix](../features/support-matrix.md) lists as supported.

## When it does not fit

- The system must become faster, or needs hard bounds on response times. rcllf does
  not make callbacks faster and gives no bound in wall-clock time.
- The inputs come from outside the system, and the time at which they arrive carries
  the information. Such inputs get the logical time of their arrival, which differs
  between runs, so they fall outside
  [what rcllf guarantees](time-and-coordination.md#the-determinism-claim).
- The code relies on one of the [patterns rcllf refuses](../guides/porting-guide.md),
  such as a service client that blocks until the response is there
  ([RCLLF-H009](../reference/diagnostic-codes.md#rcllf-h009)), and cannot be changed.

## What it costs { #the-tradeoff-a-declared-delay }

Every connection between two nodes has a declared logical delay d. The default is 0.
You set another value with `--after-delay` or in `execution.yaml`. A message published
at logical time `T` reaches the subscriber's callback at logical time `T + d`, however
long DDS took to deliver it.

The delay is declared, and rcllf holds the program to it: the subscriber runs its
callback for `T + d` only after the message published at `T` has arrived. A slow
delivery therefore holds the callback back in wall-clock time, and the callback still
sees the same message. rcllf trades response time for a repeatable mapping from inputs
to outputs.

rcllf leaves the wall-clock timing of callbacks to the operating system's scheduler. A
system that needs bounds on response times needs a real-time scheduler in addition to
rcllf.

## Relation to real-time ROS 2 work

Real-time ROS 2 work makes the timing of callbacks predictable.
[Casini et al.](time-and-coordination.md#references) give a response-time analysis of ROS 2 processing chains under reservation-based scheduling.
[PiCAS](https://doi.org/10.1109/RTAS52030.2021.00028) replaces the default rclcpp
executor with priority-driven, chain-aware scheduling, and
[TIDE](https://doi.org/10.3390/electronics13091658) does the same for micro-ROS. The
[LITES 2025 survey](https://drops.dagstuhl.de/entities/document/10.4230/LITES.11.1.1)
covers the field.

These approaches bound latency and fix the order of callbacks within one executor,
while the events of different nodes stay unordered. rcllf does the reverse: it fixes
the order and the data across nodes and leaves the timing to the scheduler. The two
approaches complement each other.

The declared delay of a connection follows the idea of
[Logical Execution Time (LET)](time-and-coordination.md#what-let-is). Under LET a value
becomes visible at a time the program fixes, whenever the code that computed it
finished.

The nearest precedent for rcllf is the work of
[Menard et al.](time-and-coordination.md#references) on Adaptive AUTOSAR. It
implements AUTOSAR components as reactors to remove the nondeterministic message
order of the middleware. That work needs an application and a transport built for it.
rcllf converts existing ROS 2 code. [Bateni et al.](time-and-coordination.md#references)
catalogue the sources of nondeterminism in distributed cyber-physical systems, which is
the background for running a system as several processes under a
[central coordinator](time-and-coordination.md#regime-2-federated-centralized).

## Next

- [Time, Order and Guarantees](time-and-coordination.md) states exactly what rcllf
  guarantees and where the guarantee ends.
- [Architecture](architecture.md) shows how the generated program is built and what
  decides the order of callbacks.
