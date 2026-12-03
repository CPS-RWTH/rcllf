# Fast Mode

Fast mode runs a generated program faster than wall-clock time and ends it at a fixed
logical time. Use it for a simulation or a regression check that should not wait for
the clock.

The reactor-c runtime normally waits until the wall clock reaches a tag before it runs
the reactions of that tag. In fast mode, logical time moves on as soon as the reactions
of the current tag are done. The reactions, their order and the values
they see stay the same as in a real-time run.

## Turn it on

```bash
colcon lf --package pubsub_example --fast --timeout "2 sec"
ros2 lf launch pubsub_example bringup
```

```text
[Bringup-1] ---- Elapsed logical time (in nsec): 2,000,000,000
[Bringup-1] ---- Elapsed physical time (in nsec): 3,595,091
```

`Elapsed physical time` is how long this run took on the wall clock. The program
covers 2 s of logical time in under 4 ms. The publisher's 500 ms timer fires four times
in those 2 s, and the subscriber hears all four messages.

Always give a timeout with `--fast`. Without one the program runs until it is stopped,
as fast as the host allows. `--timeout` takes any LF time literal (`2 sec`,
`2000 msec`). `colcon lf` and `colcon lf-generate` both take the two options and write
them into the
[generated files](../reference/cli.md#fast-mode-and-logical-timeout). The build keeps
fast mode until `colcon lf` runs again without `--fast`.

## Change it at launch

The generated launch file appends the words of
[`RCLLF_LF_ARGS`](../reference/environment-variables.md#rcllf_lf_args) after its own
arguments, so a built program takes both settings without a regeneration. reactor-c
keeps the last `-f` it reads. To run the same build in real time:

```bash
RCLLF_LF_ARGS="-f false" ros2 lf launch pubsub_example bringup
```

```text
[Bringup-1] ---- Elapsed logical time (in nsec): 2,000,000,000
[Bringup-1] ---- Elapsed physical time (in nsec): 2,000,936,891
```

`-o` sets the timeout, with the value and the unit as two words:

```bash
RCLLF_LF_ARGS="-f true -o 1 sec" ros2 lf launch pubsub_example bringup
```

```text
[Bringup-1] ---- Elapsed logical time (in nsec): 1,000,000,000
[Bringup-1] ---- Elapsed physical time (in nsec): 3,266,462
```

## What changes in a fast run

- **Timers fire without waiting.** A 1 ms timer fires 1000 times per logical second,
  as fast as its reactions finish. A node's `now()` returns the logical time, so the
  node does not see the wall clock fall behind.
- **Order and values stay the same.** Inputs from inside the program arrive at their
  logical delays, which do not depend on the wall clock.
- **Messages from outside the program land at the next free tag.** An
  [external topic](external-topics.md) is a topic that a node outside the converted
  system publishes. Its messages get the wall-clock time of arrival as their tag. In
  fast mode logical time is usually far ahead of the wall clock, so such a message
  lands at the next free tag instead. Feed external topics only to a program that runs
  in real time.
- **A topic [anchored at `header.stamp`](external-topics.md#anchoring-a-topic-at-headerstamp)
  needs real time.** `colcon lf-generate --fast` refuses a system with one, and a
  launch-time `-f true` makes the program exit with code 3.
- **Output deadlines stay silent.** An
  [output deadline](execution-config.md#publishers-output-deadline) is a bound on the
  wall-clock time between a tag and the publishes of its reactions. Logical time runs
  ahead of the wall clock, so no publish is reported late.

## Limits

- **A federation must run in real time.** In a fast run, a publisher process runs
  ahead of its subscriber, and the subscriber reports messages as timed out. In a
  fast 2 s run of `pubsub_example` as two processes, the subscriber hears 2 of the 4
  messages.
  Generate and run a [federation](federation.md) without `--fast`.

## Next steps

- [Record and Analyze a Trace](tracing.md): record a fast run and measure it.
- [execution.yaml](execution-config.md): every key, including the output deadline.
