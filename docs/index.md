---
title: rcllf
hide:
  - navigation
  - toc
---

<div class="rlf-hero" markdown>

# rcllf

<p class="rlf-tagline"><strong>Deterministic ROS 2 nodes, coordinated by Lingua Franca.</strong></p>

[Get Started :material-arrow-right:](getting-started/index.md){ .md-button .md-button--primary }

</div>

rcllf reads a ROS 2 Jazzy C++ application, its node sources and its launch file, and
generates a [Lingua Franca](https://www.lf-lang.org/) (LF) program that calls your
existing callbacks in a fixed, repeatable order. Your node code stays unchanged, and
ROS 2 still carries the messages over DDS.

## Try it

rcllf is tested in Docker on x86_64 Linux and is experimental on
[arm64 boards such as the NVIDIA Jetson](getting-started/arm64-jetson.md). You need
Git, Docker 20.10 or later, Docker Compose v2 or later and about 8 GB of free memory.

```bash
git clone --branch v0.2.2 https://github.com/CPS-RWTH/rcllf.git
cd rcllf
git submodule update --init third_party/reactor-c
docker compose build dev
docker compose run --rm dev
# inside the container:
cd packages && source install/setup.bash
colcon lf --package pubsub_example && source install/setup.bash
ros2 lf launch pubsub_example bringup
```

Every 500 ms the publisher node logs a `Publishing:` line, and the subscriber node then
logs an `I heard:` line with the same values.

## What rcllf makes repeatable

Stock ROS 2 means the same nodes started with `ros2 launch` and the normal ROS 2
executor, without rcllf. Under stock ROS 2, the executor runs callbacks in the order
in which timer events and messages arrive. Two runs of the same system can therefore
run the callbacks in a different order, and a callback can receive a different
message. rcllf makes the order of callbacks and the received messages repeatable, both
when the system runs in one process and when rcllf splits it into
[several processes](features/federation.md) with the default settings. The timing
stays as it is under stock ROS 2.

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
    [publication correspondence](features/correspondence.md), for a publish that meets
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

## Where to go next

- **You are new to rcllf.** The [Quickstart](getting-started/index.md) runs two
  examples as stock ROS 2 and under rcllf. Getting Started continues from there, and
  the [examples](examples/index.md) follow.
- **You want to convert your own system.** Read the Quickstart and
  [How rcllf Works](getting-started/how-rcllf-works.md), then
  [Run rcllf on Your Workspace](guides/bring-your-own-code.md).
- **You want to check the guarantees.**
  [Time, Order and Guarantees](design/time-and-coordination.md#three-kinds-of-determinism)
  states the exact conditions and limits of the order, the received message and the
  timing, and [Why rcllf](design/design-principles.md)
  compares rcllf with other real-time ROS 2 work.
- **You are looking something up.** The Reference tab starts with
  [Troubleshooting](reference/troubleshooting.md). The
  [Support Matrix](features/support-matrix.md) lists the supported ROS 2 features.
