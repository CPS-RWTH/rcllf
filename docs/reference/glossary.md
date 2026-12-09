# Glossary

The terms of the documentation in alphabetical order. Each entry starts with where the
term comes from, *LF* (Lingua Franca), *rcllf* or *ROS 2*, and ends with the page that
covers the topic.

## Acknowledge { #acknowledge }

*rcllf.* To list a [hazard code](#hazard) under `acknowledged_hazards` in
`execution.yaml`. The Generate step then goes on in spite of the hazard. The construct
still does not work in the generated program. See
[Diagnostic Codes](diagnostic-codes.md).

<a id="admitted-edge-legacy-edge"></a>

## Admitted edge { #admitted-edge }

*rcllf.* An [edge](#edge) on which rcllf delivers to the subscriber exactly the
message that each publish produced. An edge is admitted when the publish comes from a
timer or subscription callback and rcllf knows a bound on how many messages that
callback publishes. The log of a run has one `rcllf corr: admitted edge` line for each.
See [Message delivery](../guarantees/delivery.md#when-it-applies).

## `after` delay { #after-delay }

*LF.* A delay on a [connection](#port) that moves the receiving reaction to a later
logical time: the sender's logical time plus the delay. An example is
`a.out -> b.in after 5 msec`. The delay is declared in the program. The time DDS needs
for the message does not change it. See
[Time and order](../guarantees/index.md#why-after-delays-are-a-let-style-contract-not-a-latency-measurement)
and [execution.yaml](execution-yaml.md#the-after-delay-default).

## Anchor { #anchor }

*rcllf.* The rule that gives a message of an [external topic](#external-topic) its
[tag](#tag). With the default anchor the tag is the wall-clock time of the arrival.
With `anchor: stamp` the tag is derived from the `header.stamp` of the message. See
[execution.yaml](execution-yaml.md#external_topics).

## Binding { #binding }

*rcllf.* The rcllf library (`ros2_lf_binding`) through which LF reactions call your
callbacks. At the start of a run the binding connects each callback to its reaction
and logs a `Bound` line for it. See
[Binding Internals](https://github.com/CPS-RWTH/rcllf/blob/main/docs/internals/binding.md).

## Callback group { #callback-group }

*ROS 2.* A set of callbacks of one node. The ROS 2 executor runs the callbacks of a
MutuallyExclusive group one at a time and the callbacks of a Reentrant group in
parallel. rcllf generates one reactor for each MutuallyExclusive group and one reactor
for each callback of a Reentrant group. See [How rcllf works](../start/how-it-works.md).

## Claim { #claim }

*rcllf.* A statement rcllf makes about a run, with the conditions under which it
holds. See [Time and order](../guarantees/index.md#the-determinism-claim).

## Component manager { #component-manager }

*rcllf.* The part of the binding (`lf_component_manager`) that loads the component
libraries of a system into the generated program. The callbacks of the loaded nodes
run only as LF reactions. See
[Lifecycle, components, callback groups](../tutorials/node-structure.md).

## Connection { #connection }

*LF.* See [Port](#port).

## Coordination regime { #coordination-regime }

*LF.* The way logical time is kept consistent across all reactors of a program. LF
has three regimes, and rcllf generates all three:

- **Unfederated.** The program is one process. This is the default.
- **Federated, centralized.** The program is several processes, and the [RTI](#rti)
  permits every advance of logical time. `--federate` selects it.
- **Federated, decentralized.** The program is several processes, and each one decides
  by itself when it advances. This regime is experimental.

See [Time and order](../guarantees/index.md#the-three-coordination-regimes).

## Decentralized coordination, STP, tardy { #decentralized-coordination-stp-tardiness }

*LF.* The federated [coordination regime](#coordination-regime) in which no central
process permits the advance of logical time. Each [federate](#federate) waits for a
fixed time, the safe-to-process (STP) offset, before it processes a tag. A message that
arrives after its tag was processed is tardy, and a tardy handler deals with it. rcllf
generates this regime as an experimental option (`--coordination decentralized`). See
[Split into several processes](../guides/federation.md#coordination-mode).

## Diagnostic code { #diagnostic-code }

*rcllf.* A code such as `RCLLF-H009` that the Analyze step, the Generate step or the
running program prints. See [Hazard](#hazard) and
[Diagnostic Codes](diagnostic-codes.md).

## Drain { #drain }

*rcllf.* The reaction on the subscriber side of an [admitted edge](#admitted-edge). It
takes the messages that were published at one tag and runs the subscription callback
once for each. See [Message delivery](../guarantees/delivery.md#how-you-see-it).

## Edge { #edge }

*rcllf.* One publisher-to-subscriber connection on a topic. A topic with two
publishers and one subscriber has two edges.

## `example-tested` { #example-tested }

*rcllf.* An evidence label of the support matrix. It means: "an example of the feature
is analyzed and generated by the playground in CI, with no evaluation run behind it.
Some of these examples also run in the CI runtime smoke tests". Up to version 0.2.2
the label was named `experimental`. See
[Support matrix and limits](../guarantees/support-matrix.md).

## External topic { #external-topic }

*rcllf.* A topic whose messages come from outside the generated program, for example
from a sensor driver, `ros2 topic pub` or a rosbag. It is listed under
`external_topics` in `execution.yaml`. Each message enters the program through a
[physical action](#physical-action). See
[execution.yaml](execution-yaml.md#external_topics).

## Fan-in group { #fan-in-group }

*rcllf.* Several [admitted edges](#admitted-edge) into one subscription. Their
messages are delivered in one fixed order, by logical time and then by the
[rank](#rank) of the publisher. See
[Message delivery](../guarantees/delivery.md#several-publishers-into-one-subscription).

## Fast mode { #fast-mode }

*LF.* A run in which the LF runtime does not wait for the wall clock. The program
processes its events one after the other as fast as the callbacks allow. See
[Simulate a plant, run faster than real time](../guides/simulation.md).

<a id="federate-federation"></a>

## Federate, federation { #federate }

*LF.* A federate is one LF program of a system that runs as several processes. The
federation is the set of all federates of the system. DDS still carries the messages
between the processes, and the [RTI](#rti) coordinates logical time between them.
`colcon lf-generate --federate` generates a federation. See
[Split into several processes](../guides/federation.md).

## Generated program { #generated-program }

*rcllf.* The Lingua Franca program that rcllf generates for one [system](#system),
compiled together with your node code. `ros2 lf launch` starts it. See
[How rcllf works](../start/how-it-works.md).

## Hazard, hazard code { #hazard }

*rcllf.* A hazard is a construct rcllf cannot run with its guarantees. Each kind has a
code `RCLLF-Hnnn`. A hazard of the level `error` stops the Generate step. Listing the
code under `acknowledged_hazards` in `execution.yaml` lets generation go on. See
[Acknowledge](#acknowledge) and [Diagnostic Codes](diagnostic-codes.md).

## Ingress { #ingress }

*rcllf.* The thread of the [binding](#binding) that takes a message from outside the
program when it arrives and schedules a [physical action](#physical-action) for it.
[External topics](#external-topic) and requests such as `ros2 param set` enter the
program this way.

## Join { #join }

*rcllf.* The wait of an [admitted edge](#admitted-edge) for a message that has been
published and has not arrived yet. The key `join` in `execution.yaml` sets whether the
program waits (`blocking`) or delivers at a later, fixed tag (`deferred`). See
[execution.yaml](execution-yaml.md#correspondence-bounds).

## Launch stem { #launch-stem }

*rcllf.* The name of a launch file without `.launch.py`. `ros2 lf launch` takes the
package name and the launch stem, for example `ros2 lf launch pubsub_example bringup`.

## Legacy edge { #legacy-edge }

*rcllf.* An [edge](#edge) that is not [admitted](#admitted-edge). Its callback takes
the message DDS has delivered by the time the callback runs. The logs and the
configuration use the word "legacy" for it. See
[Message delivery](../guarantees/delivery.md#stale-or-no-message).

## LET (logical execution time) { #let-logical-execution-time }

A timing model in which the inputs and the outputs of a task are fixed to logical
points in time, however long the task runs. An [`after` delay](#after-delay) gives the
communication between two nodes this property. See
[Time and order](../guarantees/index.md#what-let-is).

## `lfc` { #lfc }

*LF.* The Lingua Franca compiler. It turns the generated `.lf` file into the C and C++
sources of the program. See [How rcllf works](../start/how-it-works.md).

## Logical time { #logical-time }

*LF.* A timestamp that the program computes instead of reading it from the clock.
Callbacks run in the order of their logical times. All reactors of a program share
one logical time, and it does not advance while a reaction runs. Under rcllf the clock
of a node shows logical time. See
[Time and order](../guarantees/index.md#logical-time-and-tags).

## Message, sample { #message }

*ROS 2.* Both words name one item of data that a publisher sends on a topic. The
guides and the tutorials say message. The Guarantees and Reference pages also say
sample, the DDS word.

## Microstep { #microstep }

*LF.* The counter in a [tag](#tag). It orders events at the same logical time. A
connection with `after 0` delivers its value one microstep later, at the same logical
time. See [Services](../tutorials/services-and-actions.md).

## Outcome { #outcome }

*rcllf.* The recorded result of one delivery on an [admitted edge](#admitted-edge).
`MATCHED` means the message arrived. `LOST` and `TIMED_OUT` are two of the outcomes
for a message that did not. See [Message delivery](../guarantees/delivery.md#outcomes).

## Physical action { #physical-action }

*LF.* An LF event whose tag comes from the wall clock when it is scheduled, used for
input from outside the program. A logical action is an event that a reaction schedules
at a logical time.

## Physical time { #physical-time }

*LF.* The time the wall clock shows. The guides and the tutorials call it wall-clock
time. The LF runtime waits until physical time reaches a tag before it runs the
reactions of that tag. `std::chrono::steady_clock::now()` returns physical time under
rcllf too. See
[Troubleshooting](../guides/troubleshooting.md#steady_clocknow-returns-wall-time).

## Plant { #plant }

*rcllf.* A simulated physical system, for example a vehicle, that the program runs in
a closed loop. See
[Simulate a plant, run faster than real time](../guides/simulation.md).

## Port, connection { #port }

*LF.* A reactor sends values on an output port. A connection carries them to an input
port of another reactor. At one logical time, a reaction that reads a port runs after
the reaction that writes it. See [How rcllf works](../start/how-it-works.md).

## Publication correspondence { #publication-correspondence }

*rcllf.* The feature that delivers to a subscriber exactly the message that each
publish produced. The subscription callback runs once for each publish, at a fixed
tag, and each delivery is recorded with an [outcome](#outcome). It holds on
[admitted edges](#admitted-edge). See
[Message delivery](../guarantees/delivery.md).

## Rank { #rank }

*rcllf.* The alphabetical position of a publisher among the publishers of a
[fan-in group](#fan-in-group). Messages with the same logical time are delivered in
the order of the ranks. See
[Message delivery](../guarantees/delivery.md#several-publishers-into-one-subscription).

## Reaction { #reaction }

*LF.* A block of code the LF runtime runs when its trigger fires, the counterpart of a
callback. A trigger is a timer, a value on an input port, an action, or the start or
the stop of the program. Each generated reaction calls one callback of your node. See
[How rcllf works](../start/how-it-works.md).

## Reactor { #reactor }

*LF.* An LF component, the counterpart of a node. A reactor has ports, timers, state
and reactions. rcllf generates one reactor for each node, and inside it the reactors
for its [callback groups](#callback-group). See
[How rcllf works](../start/how-it-works.md#node-structure).

## reactor-c { #reactor-c }

*LF.* The LF runtime for programs in C. It runs the reactions of the generated
program in the order of their tags. rcllf builds it from the `third_party/reactor-c`
submodule.

## Reconcile { #reconcile }

*rcllf.* The check at the end of a run that every publish on an
[admitted edge](#admitted-edge) ended with exactly one [outcome](#outcome). The log
reports it as a `reconcile` line. See
[Message delivery](../guarantees/delivery.md#what-the-log-says).

## Resolved model { #resolved-model }

*rcllf.* The file `resolved_model.json` that the Generate step writes. It records
every value the generated program runs with, such as topic names, QoS settings, timer
periods and parameter values, and where each value came from. See
[Resolved Configuration Model](https://github.com/CPS-RWTH/rcllf/blob/main/docs/internals/resolved-model.md).

## RID (reaction ID) { #rid-reaction-id }

*rcllf.* The number rcllf gives each callback of the system, so that a reaction can
name the callback it calls. The `Bound` lines of a run show it. See
[ADR 0002](https://github.com/CPS-RWTH/rcllf/blob/main/docs/internals/adr/0002-rid-assignment.md).

<a id="rti-run-time-infrastructure"></a>

## RTI (run-time infrastructure) { #rti }

*LF.* The LF process that coordinates logical time between the
[federates](#federate) of a system. It carries no messages of the application. Under
centralized coordination it permits each advance of logical time, so the system stops
advancing while the RTI or one federate cannot be reached. See
[Split into several processes](../guides/federation.md).

## Soundness { #soundness }

*rcllf.* The property that the model from the Analyze step matches the real system.
The soundness checker records a stock ROS 2 run and compares its publishers and
subscriptions with the model. See [Inspect a system](../guides/inspect.md).

## Start tag { #start-tag }

*LF.* The first [tag](#tag) of a run. The logs count logical time from it.

## Stock ROS 2 { #stock-ros-2 }

The same nodes started with `ros2 launch` and the normal ROS 2 executor, without
rcllf.

## Stub (`stub_t`) { #stub-stub_t }

*rcllf.* The type of a port that carries a count instead of a message. A port of a
service, an action or a [legacy edge](#legacy-edge) holds how many requests, responses
or publishes happened. The receiving reaction runs its callback that many times. The
message itself travels over DDS. See [How rcllf works](../start/how-it-works.md).

## Synchronizer { #synchronizer }

*ROS 2.* A `message_filters` object that collects messages from several topics and
calls one callback with a matching set. See
[Use synchronizers and tf2](../guides/synchronizers-and-tf2.md).

## System { #system }

*rcllf.* The nodes that one launch file starts. rcllf generates one program for each
system and names it by the package and the [launch stem](#launch-stem), for example
`pubsub_example/bringup`.

## Tag { #tag }

*LF.* A logical time plus a counter, the [microstep](#microstep), that orders events
at the same logical time. The LF log prints a tag as `(logical time, microstep)`. Two
events with the same logical time and different microsteps have the same order in
every run.

## Take mode { #take-mode }

*rcllf.* Whether a subscription's take waits for a message whose count rcllf does not
know (`block`) or gives up at once (`skip`). `skip` is the default. A take always
waits for a message that rcllf has counted, up to the [timeout](#timeout). See
[execution.yaml](execution-yaml.md#take_mode-and-maxwait_ms).

## Timeout (`maxwait_ms`) { #timeout }

*rcllf.* The longest time a take waits for a message that has been published and has
not arrived. A message that has not arrived by then is reported as missing. The logs
print the timeout as `T`. See
[Message delivery](../guarantees/delivery.md#when-a-message-is-missing).

## `validated` { #validated }

*rcllf.* An evidence label of the support matrix. It means: "exercised by a system
whose evaluation runs report the feature as supported (complete, covered and reconciled
traces). The rcllf paper describes the evaluation systems and their run data, which are
kept outside this repository". See
[Support matrix and limits](../guarantees/support-matrix.md).

## Wall-clock time { #wall-clock-time }

The time the clock of the computer shows. [Time and order](../guarantees/index.md)
calls it [physical time](#physical-time).

## Worker { #worker }

*LF.* A thread of the LF runtime. The runtime runs the reactions of one tag on its
workers, so two reactions that do not depend on each other can run in parallel. The
number of workers is the
[`workers`](execution-yaml.md#workers) setting.
