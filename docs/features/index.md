# Features

Each feature below changes one part of how a converted system behaves or how you
inspect it. They are grouped by what you want to do: control which message a callback
receives, run the generated program, synchronize topics and look up transforms, drive a
simulator, and inspect a system and its runs.

A feature marked *experimental* is generated and smoke-tested, and no evaluation run
has measured it yet. An *evaluation run* is one of the measured runs of the rcllf
paper; their data is kept outside this repository. The
[Support Matrix](support-matrix.md) gives the status and the limits of every feature.

## Message delivery

- [Publication Correspondence](correspondence.md): the message that each subscriber
  callback receives at a fixed logical time, and the conditions a publisher must meet
  for rcllf to give that guarantee.
- [Missing Messages](missing-messages.md): what your node and the log see when a
  message does not arrive in time.
- [External Topics](external-topics.md): how messages enter the program from a node
  outside the converted system, such as a driver or a bag.

## Running a system

- [Fast Mode](fast-mode.md): run a test or simulation faster than the wall clock and
  end it at a fixed logical time.
- [Run as Several Processes (Federation)](federation.md): split the generated program
  into one process per node (supported), or per launch process or in your own grouping,
  on one host or several (experimental).

## Synchronizers and transforms

- [message_filters Synchronizers](message-filters.md): a node that fuses two topics
  with `ExactTime` or `ApproximateTime`.
- [BoundedNearestToAnchor Synchronizer](bna-synchronizer.md) (experimental): a hard time
  window and a decision for every message of one topic.
- [tf2 Lookups](tf2.md) (experimental): a node that looks up transforms.

## Simulation

- [Simulated Plants](plants.md) (experimental): a node that steps a simulator, such as
  MuJoCo, in a closed loop.

## Inspecting a system

- [System Graphs](visualizations.md): draw the system that the analyzer read, before
  you generate code.
- [Record and Analyze a Trace](tracing.md): measure the latency, ordering, CPU use and
  drops of a run.
- [Check the Model Against a Real Run (Soundness Checker)](soundness.md): find
  connections that the analyzer missed.

## Next steps

- [Support Matrix](support-matrix.md): the status, limits and diagnostic codes of every
  feature.
- [execution.yaml](execution-config.md): every key that sets a feature per node or per
  topic.
