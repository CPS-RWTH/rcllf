---
title: rcllf
hide:
  - navigation
  - toc
---

<div class="rlf-hero" markdown>

# rcllf

<p class="rlf-tagline"><strong>Deterministic ROS 2 nodes, coordinated by Lingua Franca.</strong></p>

[Get Started :material-arrow-right:](start/quickstart.md){ .md-button .md-button--primary }

</div>

rcllf reads a ROS 2 Jazzy C++ application, its node sources and its launch file, and
generates a [Lingua Franca](https://www.lf-lang.org/) (LF) program that calls your
existing callbacks in a fixed, repeatable order. Your node code stays unchanged, and
ROS 2 still carries the messages over DDS.

## What you get

Stock ROS 2 means the same nodes started with `ros2 launch` and the normal ROS 2
executor, without rcllf. Under stock ROS 2, the executor runs callbacks in the order
in which timer events and messages arrive. Two runs of the same system can therefore
run the callbacks in a different order, and a callback can receive a different
message. rcllf makes the order of callbacks and the received messages repeatable, both
when the system runs in one process and when rcllf splits it into
[several processes](guides/federation.md) with the default settings.

<div class="grid cards" markdown>

-   :material-sort-numeric-ascending:{ .lg .middle } **The order of callbacks**

    ---

    rcllf gives every timer tick a *logical time*: the time at which the tick is due,
    computed from the timer's period instead of read from the clock. A message gets
    the logical time of the callback that published it, plus a delay that is zero
    unless you set one. Callbacks run in the order of their logical times.

    When several callbacks have the same logical time, the generated program fixes
    their order: a callback that receives a message runs after the callback that
    published it. Thread scheduling and DDS delivery do not change this order.
    Callbacks that exchange no messages can run at the same time on different threads.

-   :material-email-check-outline:{ .lg .middle } **The message a callback receives**

    ---

    A subscriber's callback receives exactly the message that each publish produced,
    in every run. rcllf guarantees this, as
    [publication correspondence](guarantees/delivery.md), for a publish that meets
    two conditions:

    1. The publish is called from a timer callback or a subscription callback.
    2. rcllf knows the largest number of messages that this callback publishes in one
       run. It reads the bound from the code or from a setting.

    If such a message does not arrive in time, rcllf reports it as missing in the log.

    A publish that fails either condition, for example a publish from a service
    handler, works as under stock ROS 2: the subscriber's callback takes the message
    that DDS has delivered by the time the callback runs. Which message that is
    depends on DDS timing and can differ between runs.

-   :material-timer-sand:{ .lg .middle } **The timing stays as it is**

    ---

    The wall-clock time at which a callback runs, and how long it takes, depend on the
    operating system, the CPU load and DDS. rcllf leaves them as they are under stock
    ROS 2.

</div>

## Try it

In the [dev container](start/install.md), one command converts a package and builds
the result, and a second runs it:

```bash
colcon lf --package pubsub_example && source install/setup.bash
ros2 lf launch pubsub_example bringup
```

The [Quickstart](start/quickstart.md) starts the container and shows the log of this
run next to a stock ROS 2 run.

## Where to go

- **[Start](start/install.md).** Install rcllf, run the
  [Quickstart](start/quickstart.md), and read
  [how rcllf works](start/how-it-works.md), when it fits and how it relates to other
  real-time ROS 2 work.
- **[Tutorials](tutorials/index.md).** Example systems in order, from a single timer to
  a braking system with a simulator.
- **[Use it on your system](guides/run-on-your-workspace.md).** Convert your own
  workspace, configure the execution, split a system into several processes, and look
  up an error under [Troubleshooting](guides/troubleshooting.md).
- **[Guarantees](guarantees/index.md).** The exact conditions and limits of the order,
  the received message and the timing, and the
  [Support Matrix](guarantees/support-matrix.md) of ROS 2 features.
- **[Reference](reference/cli.md).** The commands, `execution.yaml`, environment
  variables, diagnostic codes and the trace schema.
