# FAQ

## Do I have to change my node code?

Usually not. rcllf reads your C++ node sources and your Python launch file and
generates a Lingua Franca program that calls your existing callbacks. A package
converts without changes when it meets the
[requirements](bring-your-own-code.md#what-rcllf-needs-from-your-package), mainly
these three:

- The node creates its timers, publishers and subscriptions in the constructor.
- Each callback is an inline lambda or `std::bind(&Class::method, this)`.
- The node class has a constructor that takes `rclcpp::NodeOptions`.

For a node that differs, rcllf prints a warning or refuses the system, and the message
says what to change.

## Do I need to know Lingua Franca?

No. The Lingua Franca compiler and its runtime are in the container, and `colcon lf`
runs all steps. You never write the generated program. You can read it under
`lf-analysis/<package>/<launch>/lf/*.lf`, and
[Your First LF Run](../getting-started/first-lf-run.md#4-generate) explains one such
file part by part.

## What is supported, and what is not?

rcllf converts ROS 2 Jazzy C++ nodes that a Python launch file starts, on Fast DDS. It
does not convert Python nodes. The [Support Matrix](../features/support-matrix.md)
lists every ROS 2 feature with its state.

[`ros2 lf scan`](../reference/cli.md#ros2-lf-scan) says for each launch file of your
workspace whether it converts, before you build anything.

## Why does the first start take minutes?

The first `docker compose run --rm dev` builds the rcllf runtime and a
[default set of examples](../getting-started/installation.md#what-the-first-start-builds).
To build another package, name it in `ENTRYPOINT_PACKAGES`.

## Can I run it without Docker?

No. rcllf is supported and tested only in the container on x86_64 Linux, and
[arm64 boards](../getting-started/arm64-jetson.md) such as the Jetson Orin are
experimental. [Installation and Platforms](../getting-started/installation.md) gives
the status of macOS, Windows and a host without Docker.

## How do I run the converted system? Why not `ros2 launch`?

Run [`ros2 lf launch <package> <launch stem>`](../reference/cli.md#ros2-lf-launch), for example
`ros2 lf launch pubsub_example bringup`. The launch stem is the name of your launch
file without `.launch.py`. `ros2 lf list` prints the systems that are built.

`ros2 launch` with your original launch file still starts the system as stock ROS 2.
The generated program has a launch file of its own in the generated package, and
`ros2 lf launch` finds it from the package name and the launch stem.

## How do I see what rcllf did?

- **The log of the run.** Every callback that rcllf calls has a `Bound timer` or
  `Bound subscription` line. Every topic with publication correspondence has an
  `rcllf corr: admitted edge` line.
  [Quickstart step 3](../getting-started/index.md#3-run-it-under-rcllf) explains both
  kinds of line.
- **The generated program.** Open `lf-analysis/<package>/<launch>/lf/*.lf`.
- **The graphs.** `colcon lf-analyze` draws the launch tree and the system as
  [System Graphs](../features/visualizations.md).

## What does `RCLLF-H007` (or another code) mean?

A message that starts with `RCLLF-` and a code reports a construct that rcllf cannot
run with its guarantees. [Diagnostic Codes](../reference/diagnostic-codes.md) has the
level, the meaning and the fix for each code.

A code of the level `error` stops the Generate step. Listing the code under
`acknowledged_hazards` in [`execution.yaml`](configure-execution.md) does not fix the
problem. It only lets
generation go on, and the construct still does not work in the program. A callback
that the analyzer could not read, for example, never runs.

## What exactly does "deterministic" mean here?

rcllf makes two things repeatable from run to run, under the conditions that
[Time, Order and Guarantees](../design/time-and-coordination.md#three-kinds-of-determinism)
states:

- **The order of callbacks.** Callbacks run in the order of their logical times. Thread
  scheduling and DDS delivery do not change this order.
- **The message a callback receives.** On a topic with publication correspondence, a
  subscriber's callback receives exactly the message that each publish produced.

The timing stays as it is. The wall-clock time at which a callback runs, and how long
it takes, depend on the operating system and the CPU load.

## Does it make my system faster or real-time?

No. rcllf fixes the order of callbacks and the message each one receives. It does not
make anything faster, and it neither shortens nor bounds latencies.

## Real time or fast mode?

By default a program runs in real time. The runtime waits until the wall clock reaches
the logical time of each event. In [fast mode](../features/fast-mode.md) (`--fast`
together with `--timeout`) it does not wait. A simulation or a regression test then
covers its logical time in much less wall-clock time, with the same callbacks, order
and values. Fast mode is not supported for a system that runs as several processes.

## Does it work across several machines?

One program in one process is the supported setup. One process per node
([`--federate per-node`](../features/federation.md)) is supported on one host.
[Several hosts](../features/federation.md#several-hosts) are experimental.

## My package does not convert. What now?

Run `ros2 lf scan` on the workspace. It says for each launch file whether it converts
and why not. [Troubleshooting](../reference/troubleshooting.md) has an entry for each
message, and
[Run rcllf on Your Workspace](bring-your-own-code.md#three-outcomes-and-what-to-do-next)
shows the three outcomes on real packages.
