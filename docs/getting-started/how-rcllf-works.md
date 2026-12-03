# How rcllf Works

In a stock ROS 2 system, the executor of each process decides when a callback runs. It
takes timer events and messages in the order in which they arrive, so that order can
change from run to run. Under rcllf, a generated Lingua Franca (LF) program decides.
It holds all nodes that one launch file starts, gives every timer tick and every
message a logical time, and calls your callbacks in the order of their logical times.
Your node classes and callbacks stay as they are.

## The steps

[`colcon lf --package <package>`](../reference/cli.md) runs the first four steps on
every launch file of the package. `ros2 lf launch` then runs the result.

| Step | Command | Reads | Writes |
|---|---|---|---|
| [Analyze](first-lf-run.md#2-analyze) | `colcon lf-analyze` | the launch files and the C++ node sources, without running them | `system.json`: the nodes, their callbacks, and the topics, services and actions between them |
| [Configure](first-lf-run.md#3-configure) | `colcon lf-configure` | `system.json` | `config/execution.yaml`, the settings file you edit, and `config/execution.reference.yaml` |
| [Generate](first-lf-run.md#4-generate) | `colcon lf-generate` | `system.json` and `execution.yaml` | the LF program, and a colcon package that builds it |
| [Build](first-lf-run.md#5-build) | `colcon lf-build` | the generated package and your node sources | one executable and a launch file for it |
| [Run](first-lf-run.md#6-run) | `ros2 lf launch <package> <launch stem>` | the executable and the launch file of a built system; `ros2 lf list` prints the built systems | the log of the run |

### Configure

`colcon lf-configure` writes two files into `config/` next to `system.json`:

- `config/execution.yaml` is the file you edit to
  [change a setting](../guides/configure-execution.md), such as the number of threads
  that run callbacks. As written it sets nothing, so the program runs with the default
  settings.
- `config/execution.reference.yaml` lists every setting you can put into
  `execution.yaml`, with its default.

### What the generated program contains

| In your ROS 2 system | In the LF program |
|---|---|
| a launch file | one program, with a main reactor that holds the nodes |
| a node | a reactor |
| a callback | a reaction that calls it through the binding |
| a timer | an LF timer with the same period |
| a topic, service or action between two nodes of the system | a connection between their reactors |

For a topic, rcllf splits the work between ROS 2 and LF. ROS 2 still carries each
message over DDS. The LF connection carries how many messages a reaction published, so
the LF runtime runs the receiving reaction once per message, at the logical time of the
publish plus the connection's `after` delay (zero by default).

## What changes at run time

- **The LF runtime decides when callbacks run.** Every callback runs as a reaction at
  a tag. The 500 ms timer of the publisher fires at 500 ms, 1000 ms, 1500 ms and so on
  after the start tag.
- **A timer fires first one period after the start of the program.** A stock ROS 2
  timer fires first one period after its creation. A start offset under
  [`timers`](../features/execution-config.md#timer-start-offsets-and-periods) in
  `execution.yaml` moves the first tick.
- **The program fixes the order.** Reactions at the same tag run in an order that the
  generated program fixes. A reaction that reads a port runs after the reaction that
  writes it. Thread scheduling and DDS delivery do not change this order.
- **One publish, one delivery.** On an
  [admitted edge](../features/correspondence.md#when-it-applies), each publish runs the
  subscriber's callback once, with the message of that publish. The log reports a
  message that does not arrive in time. An edge that is not admitted, for example one
  whose publish comes from a service handler, is a *legacy edge*: its callback takes
  the message that DDS has delivered by the time the callback runs.
- **The node clock shows logical time.** `now()` on a node's clock returns the current
  logical time. Two callbacks at the same logical time read the same value, however
  long the callbacks before them took.
- **One process by default.** All nodes of a launch file run in one process.
  [`--federate`](../features/federation.md) splits the program into several processes,
  the federates. The RTI coordinates logical time between them, so the order of
  callbacks stays the one of the single process.

## What stays the same

- Your node classes, callbacks, message types and launch files. rcllf builds a copy of
  the node sources and never edits the originals.
- DDS carries every message. rcllf decides when the callback that takes the message
  runs.
- The timing. The wall-clock time at which a callback runs, and how long it takes,
  depend on the operating system and the CPU load.

## What rcllf refuses

Some ROS 2 constructs would break these guarantees. The Analyze step reports each one
with a [diagnostic code](../reference/diagnostic-codes.md) such as `RCLLF-H009`, and
the Generate step stops when the code is an error.
[What to Change in Your Code](../guides/porting-guide.md) gives the fix for each
construct. Three common cases:

- A service client that waits for its response inside a callback (`RCLLF-H009`).
- An action server that sends feedback or a result from a thread of its own
  (`RCLLF-H011`).
- A subscription, service or publisher that the node creates outside its constructor
  (`RCLLF-H013`).

## Where to go next { #where-to-go-next }

Choose by what you want to do:

- **"Show me each ROS 2 construct under rcllf."**
  [The examples](../examples/index.md) are eleven ROS 2 systems in order, from a single
  timer to a braking system with a simulator. Each adds one construct.
- **"I want to run my own system."**
  [Run rcllf on Your Workspace](../guides/bring-your-own-code.md) takes a package or a
  workspace of yours through the four steps.
- **"I want to know what exactly is guaranteed."**
  [Time, Order and Guarantees](../design/time-and-coordination.md) states each
  guarantee with its conditions and its limits.
