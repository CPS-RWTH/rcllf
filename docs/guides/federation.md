# Split into Several Processes (Federation)

A *federation* runs one generated system as several processes that share one logical
time, on one host or on several. `colcon lf --federate` generates it and `ros2 lf launch`
starts it.

Each process is a *federate*, one LF program of the system. The *RTI* (Run-Time
Infrastructure) is the LF process that decides when each federate may advance its
logical time. DDS carries every message, as in one process, so a stock ROS 2 node can
subscribe to a topic a federate publishes.

**A federation is all-or-nothing.** It is one logical program, and every federate must
be running for it to make progress. If one federate stalls or dies, the others stop at
their next message from another federate: they print nothing more and do not exit.

## Run your own package { #quick-start }

`colcon lf` takes `--federate` for any package. In the dev container, in
`/workspace/packages`:

```bash
colcon lf --package my_robot --federate per-node
source install/setup.bash
ros2 lf list --package my_robot          # the system shows "ready (federated)"
ros2 lf launch my_robot bringup
```

`--federate per-node` makes one federate per ROS 2 node. `ros2 lf launch` starts the
RTI and every federate from the generated launch file. It runs what the last
`colcon lf` produced for that launch file. To get the one-process program back, run
`colcon lf --package my_robot` without `--federate`.

For `pubsub_example`, two Compose services run these steps:

```bash
docker compose --profile federation run --rm lf-build-federated     # generate and build
docker compose --profile federation run --rm lf-pubsub-federated    # RTI and both federates, 30 s
```

The log shows the RTI and the two federates, one per node:

```text
[RTI-1] RTI: Number of federates: 2
[RTI-1] RTI: Listening for federates.
[federate__publisher_node-2] [INFO] [...] [rcllf_binding.corr]: rcllf corr: admitted egress edge 0 (global 0) PublisherNode -> /subscriber_node on '/sensor_data' (d = 0 ns, L = 200000000 ns)
[federate__subscriber_node-3] [INFO] [...] [rcllf_binding.corr]: rcllf corr: admitted ingress edge 0 PublisherNode -> SubscriberNode on '/sensor_data' (d = 0 ns, T = 100000000 ns, ...)
[RTI-1] RTI: All expected federates have connected. Starting execution.
[federate__publisher_node-2] [INFO] [...] [publisher_node]: Publishing: temp=20.0, humidity=40.0, pressure=1013.0
[federate__subscriber_node-3] [INFO] [...] [subscriber_node]: I heard: temp=20.0, humidity=40.0, pressure=1013.0
...
[RTI-1] WARNING: Failed to accept the socket. Resource temporarily unavailable. Trying again.
...
==> Federated smoke test complete
```

Each federate is its own process. The `/sensor_data` edge is admitted on both sides:
`egress` on the publisher's side, `ingress` on the subscriber's. Every `Publishing`
line is followed by an `I heard` line with the same values. The
`Failed to accept the socket` warning is [no error](#troubleshooting).

## What changes against stock ROS 2 and against one process

| Property | Stock ROS 2 | rcllf federation |
|---|---|---|
| Failure isolation | Each node is independent. | All-or-nothing: one stalled federate stalls the federation. |
| Time | Local clock (or `/clock`) | One logical time across all federates, kept by the RTI |
| Order | No order across nodes | The same order as one process |
| Late joiners | Nodes can come and go. | None: every federate is fixed at generation. |
| Coordinator | None | The RTI |

The RTI coordinates in one of two ways. With *centralized* coordination, the default
and the supported mode, a federate advances its logical time only when the RTI allows
it, so no message arrives after the receiver has passed its logical time. A federation
then delivers the same messages in the same order as the one-process program
([Time and order](../guarantees/index.md#regime-2-federated-centralized)). With
[*decentralized* coordination](#coordination-mode), an experimental mode, federates
advance on their own and wait a fixed offset for messages from other federates.

Two things differ from one process:

- **Microsteps.** A cross-federate link without an `after` delay delivers one microstep
  after the publication, where an admitted edge inside one process delivers at the
  publication's own tag. A callback sees the difference only if it compares microsteps.
- **A wait for the network.** An admitted link between federates waits for its sample
  up to the
  [cutoff](../guarantees/delivery.md#counting-the-cutoff-from-the-tag),
  publication time + d + T. The `maxwait_ms` T is the slack that covers the network,
  and the delay d stays a logical delay.

When one publisher in federate A feeds several subscribers in federate B, the generator
emits one connection between the federates and B passes the value on inside. Several
publishers in other federates that write one subscription's topic form one
[fan-in group](../guarantees/delivery.md#several-publishers-into-one-subscription) when
every member is admitted. A group with members both inside and outside the subscriber's
federate is not admitted (`fan_in_mixed_locality`).

## Choose how nodes are grouped

`--federate` selects how nodes are grouped into federates. The Status column follows
the [Support Matrix](../guarantees/support-matrix.md).

| Mode | Argument | Result | Status |
|---|---|---|---|
| Per node | `--federate per-node` | One federate per ROS 2 node. | supported |
| Per process | `--federate per-process` | One federate per launch process: a component container, or one standalone node. Without launch information it falls back to per node. | experimental |
| Custom | `--federate path/to/federation.yaml` | Your own grouping. | experimental |

### Your own grouping

`--emit-federation-template` writes a starter file with one federate per node;
`--force` overwrites an existing one:

```bash
colcon lf-generate --emit-federation-template \
  --system-json lf-analysis/pubsub_example/bringup/system.json
# writes lf-analysis/pubsub_example/bringup/federation.yaml
```

To group nodes, move them under fewer federate names:

```yaml
system: bringup

federates:
  publisher_side:
    nodes:
      - publisher_node

  subscriber_side:
    nodes:
      - subscriber_node

after_overrides: []
```

- Every node appears in exactly one federate.
- Every federate has at least one node.
- Federate names use only `a-z`, `A-Z`, `0-9` and `_`.

### Delays on links between federates

| Connection | `after` delay |
|---|---|
| Inside one federate | `--after-delay` (0 by default, as in one process) |
| Across federates | 0, or the `after_overrides` value |

A cross-federate link has no `after` delay by default, so splitting a system into
federates adds no logical latency. To give a link a delay d > 0:

```yaml
after_overrides:
  - from: publisher_node.sensor_data
    to:   subscriber_node.sensor_data
    after: 8ms   # or '8 msec'
```

`after` takes the same time format as `--after-delay` and `execution.yaml`: `8ms`,
`500us`, `100ns`, `2s`, or `8 msec`, `500 usec`, `100 nsec`, `2 sec`. A unit is
required except for `0`. `from` and `to` are the `<instance>.<port>` names of the two
ends of a cross-federate link, as in the generated top-level `.lf` file. An entry that
names no cross-federate link stops generation with an error that lists the valid names.

## Stop a federation { #stopping-a-federation }

- **Ctrl-C on `ros2 lf launch`** stops all processes cleanly. Every federate asks for an
  LF stop, they all stop at one agreed tag and resign, and then the RTI ends.
- **`--timeout`** at generation stops the federation at that logical time. Every
  federate stops at the same tag and resigns, and the run exits with 0.
- **`rclcpp::shutdown()` in a callback** stops every federate at the logical time of
  that callback. No callback of that federate runs after it. Its end-of-run counts
  still reach the other federates, and the run exits with 0.

```bash
colcon lf --package pubsub_example --federate per-node --timeout "2 sec"
ros2 lf launch pubsub_example bringup
```

```text
[federate__publisher_node-2] [INFO] [...] [rcllf_binding.corr]: rcllf corr: complete_end sent edge 0 (global 0): 4 due of 4 sent
[federate__subscriber_node-3] [INFO] [...] [rcllf_binding.corr]: rcllf corr: complete_end received edge 0 (global 0) from epoch ...: 4 due
[RTI-1] RTI: Federate 0 has resigned.
[federate__publisher_node-2] Fed 0 (publisher_node_main): ---- Elapsed logical time (in nsec): 2,000,000,000
[RTI-1] RTI: Federate 1 has resigned.
[INFO] [federate__publisher_node-2]: process has finished cleanly [pid ...]
[INFO] [RTI-1]: process has finished cleanly [pid ...]
[federate__subscriber_node-3] Fed 1 (subscriber_node_main): ---- Elapsed logical time (in nsec): 2,000,000,000
[INFO] [federate__subscriber_node-3]: process has finished cleanly [pid ...]
```

The `complete_end` lines are the publisher's final count for the edge: it sent 4
messages before the stop tag, and the subscriber received all 4.

??? note "How the stop works, and SIGTERM"

    The generated launch file starts the RTI through `rti_guard.py`. The RTI alone ends
    with code 2 on SIGINT, before the federates could stop; the guard prevents that. An
    RTI you start yourself (the `rti` Compose service) has no guard, so do not send it
    Ctrl-C.

    **SIGTERM** (from `timeout` or `kill`) also ends the run. The RTI guard gives the RTI
    [`RCLLF_RTI_TERM_GRACE_S`](../reference/environment-variables.md#rcllf_rti_term_grace_s)
    (3 s) to agree on the stop before it passes the SIGTERM on. The generated launch
    files set
    [`RCLLF_EXIT_WITH_PARENT`](../reference/environment-variables.md#rcllf_exit_with_parent),
    so a federate ends when its launch process dies.

    A signal ends any rcllf process even when its LF stop cannot complete. After
    [`RCLLF_STOP_TIMEOUT_MS`](../reference/environment-variables.md#rcllf_stop_timeout_ms)
    (3000) without progress, and at most
    [`RCLLF_STOP_MAX_MS`](../reference/environment-variables.md#rcllf_stop_max_ms)
    (12 s) after the signal, it exits with code 124. A script that stops a run should
    wait that long before it kills the process.

    The `lf-fed-publisher` and `lf-fed-subscriber` Compose services send SIGINT when
    `FED_TIMEOUT` expires (60 s by default). The `lf-pubsub-federated` smoke service
    ends its run with `timeout 30`, which sends SIGTERM, and ignores the exit code.

## Docker Compose services

All federation services are in the `federation` Compose profile. They need the `dev`
image, which contains `lfc` and the RTI. The `rti` service runs the RTI alone, from its
own small image (target `lf-rti`).

| Service | Purpose |
|---|---|
| `rti` | The RTI alone. `docker compose --profile federation up -d rti`. |
| `lf-build-federated` | Analyze, generate and build `pubsub_example` as two federates, centralized. |
| `lf-build-federated-decentralized` | The same, decentralized. |
| `lf-pubsub-federated` | Run both federates and their own RTI in one container. |
| `lf-pubsub-federated-decentralized` | The same, for the decentralized build. |
| `lf-fed-publisher` | Run only the publisher federate against a running RTI. |
| `lf-fed-subscriber` | Run only the subscriber federate against a running RTI. |

The services read these variables;
[Environment Variables](../reference/environment-variables.md) lists every other one:

| Variable | Default | Used by | Meaning |
|---|---|---|---|
| `RTI_PORT` | `15045` | RTI, federates | TCP port of the RTI. |
| `RTI_HOST` | `localhost` | `lf-fed-*` | Host a federate connects to. |
| `RTI_NUM_FEDERATES` | `2` | `rti` | How many federates the RTI waits for. |
| `FED_TIMEOUT` | `60` | `lf-fed-*` | Seconds before the federate gets SIGINT. |
| `FEDERATION_ID` | empty (the lfc default) | `lf-fed-*` | Federation ID. Both sides must match. |

### One service per federate

```bash
docker compose --profile federation up -d rti                    # RTI in the background
docker compose --profile federation run --rm lf-fed-publisher    # terminal 1
docker compose --profile federation run --rm lf-fed-subscriber   # terminal 2
docker compose --profile federation down rti                     # when done
```

Each `lf-fed-*` service starts one federate against the running RTI, so each terminal
shows one federate's log. Start the second federate within 5 seconds of the first.
Before it connects to the RTI, each federate waits that long for its peer's topics and
otherwise exits with code 3 ([Endpoint match warm-up](#endpoint-match-warm-up)).

A federate service runs for `FED_TIMEOUT` seconds and then gets SIGINT, which stops the
whole federation. The end of a run with `FED_TIMEOUT=20` for the publisher and `30` for
the subscriber:

```text
publisher:   [federate__publisher_node-1] [INFO] [...] [publisher_node]: Publishing: temp=51.0, humidity=71.0, pressure=1044.0
subscriber:  [federate__subscriber_node-1] [INFO] [...] [subscriber_node]: I heard: temp=51.0, humidity=71.0, pressure=1044.0
publisher:   [INFO] [federate__publisher_node-1]: process has finished cleanly [pid ...]
subscriber:  [INFO] [federate__subscriber_node-1]: process has finished cleanly [pid ...]
rti:         RTI: Federate 1 has resigned.
rti:         RTI: Federate 0 has resigned.
rti:         RTI is exiting.
```

The service whose timeout fired exits with code 124, the other with 0. Both federates
print the same `Elapsed logical time`. For a longer run, raise the timeout:
`FED_TIMEOUT=300 docker compose --profile federation run --rm lf-fed-publisher`.

## Several hosts

Running a federation on several hosts is experimental. The RTI uses TCP, so a
federation runs across hosts once the network allows it:

```bash
# on the RTI host
RTI_NUM_FEDERATES=2 docker compose --profile federation up rti

# on host A
RTI_HOST=rti.host.example docker compose --profile federation run --rm lf-fed-publisher

# on host B
RTI_HOST=rti.host.example docker compose --profile federation run --rm lf-fed-subscriber
```

Each host needs:

- The federate binaries, built in the dev image.
- A route to the RTI host on `RTI_PORT`.
- The same `ROS_DOMAIN_ID`, and DDS discovery that reaches the other host (a discovery
  server where multicast is blocked).
- Synchronized clocks when an admitted edge crosses hosts. Measure the largest offset
  with chrony or PTP and set it on every host as
  [`RCLLF_XFED_CLOCK_BOUND_NS`](../reference/environment-variables.md#rcllf_xfed_clock_bound_ns),
  in decimal nanoseconds. Hosts that share one clock set
  [`RCLLF_XFED_CLOCK_SYNCHRONIZED=1`](../reference/environment-variables.md#rcllf_xfed_clock_synchronized)
  instead. Without either, the receiver refuses the other host's records.

Start all hosts within the startup peer check window, `RCLLF_DISCOVERY_TIMEOUT_MS`
(5 s by default).

Set the `maxwait_ms` of an admitted cross-host edge above the worst network delay plus
the subscriber's lag, with a margin for load. Under centralized coordination, a delay
that is too small costs timing, never values: the values and their order stay the same,
and the subscriber starts later in wall-clock time than its logical time. Under
decentralized coordination the [STP offset](#stp-offset) of each input must cover the
same delay.

A federation recovers from a failure only as a whole. For a long-running deployment,
run each federate under a supervisor (systemd, for example) that restarts the whole
federation when one federate fails.

### Endpoint match warm-up { #endpoint-match-warm-up }

DDS drops a best-effort sample that a writer publishes before it has matched the
reader. Federates started on two hosts can begin while their cross-federate endpoints
are still unmatched. So, before it connects to the RTI, each federate waits until every
local writer of a cross-federate topic has matched its readers and every local reader
its writers. `colcon lf-generate` writes the expected counts into each federate's
`system.json` as `cross_federate_topics`. An endpoint that a lifecycle node creates in
a lifecycle callback is left out, because it does not exist before logical time 0.
Each federate logs one line per endpoint and a summary:

```text
rcllf_match_warmup: stage=startup topic=/sensor_data side=writer have=1 want=1 matched=1 match_us=1079 lost=0
rcllf_match_warmup: stage=startup targets=1 matched=1 timed_out=0 longest_match_us=1079 timeout_ms=5000
```

[`RCLLF_MATCH_WARMUP_MS`](../reference/environment-variables.md#rcllf_match_warmup_ms)
bounds the wait. Its default is the discovery budget `RCLLF_DISCOVERY_TIMEOUT_MS`
(5000). On a timeout, the federate logs a FATAL line that names the topic and the
counts, and exits with code 3.

## Decentralized coordination (experimental) { #coordination-mode }

`--coordination {centralized,decentralized}` on `colcon lf-generate` and `colcon lf`
selects the LF coordination mode. `centralized` is the default. A custom
`federation.yaml` may set `coordination:` itself; the flag wins when both are given.

`decentralized` emits LF's `coordination: decentralized` target property
([regime 3](../guarantees/index.md#regime-3-federated-decentralized)).
Federates advance without asking the RTI. Each input from another federate waits a
*safe-to-process (STP) offset*, and a message can arrive *tardy*: after the receiver
already processed its tag. The STP handler only logs a tardy message, and a stalled
federate still stalls the whole federation.

### STP offset

Each cross-federate input gets an STP offset and a reaction that logs a tardy message.
Set the offset per link next to `after`:

```yaml
coordination: decentralized
after_overrides:
  - from: publisher_node.sensor_data
    to:   subscriber_node.sensor_data
    after: 5ms
    stp_offset: 20ms
```

`stp_offset` is 10 ms when unset, a starting point to tune rather than a measured
value. Under centralized coordination the key has no effect.

- **Only a federate with its own source of events can see a tardy message.** A federate
  whose only trigger is the input from another federate is never ahead of that input.
  The two-federate `pubsub_example` has this shape, so it shows no tardy message
  whatever the offset.
- **One message per logical time on a link that is not admitted.** The receiver has
  already processed a logical time when a second message of that time arrives. Such a
  link exits with code 3 when its publisher writes it twice at one time. Keep one write
  per time, or put the publishers in the subscriber's federate.
- **Admitted links stay admitted.** A tardy record does not end the run. Each of its
  messages ends `LOST` and runs the subscription's `message_lost` callback once, where
  `rcllf_message_lost_context()` reports `tardy = 1`
  ([Message delivery](../guarantees/delivery.md)). In a fan-in group, a tardy record
  ends `LOST`, and when the group already delivered a later message of that time, the
  run exits with code 3.
- **Two more edges stay legacy**: a cross-federate edge with `after 1 nsec` (its sender
  needs at least 2 ns), and an edge that feeds a
  [BoundedNearestToAnchor synchronizer](synchronizers-and-tf2.md#bna) over a federation
  link.

### Budget check

A decentralized link holds without a tardy message when its delay and STP offset cover
the worst delivery:

    d + W >= L + eps + X + W_send

| Symbol | Meaning | Where it is set |
|---|---|---|
| `d` | The link's `after` delay | `after` |
| `W` | The link's STP offset (alias `absent_after`, 10 ms when unset) | `stp_offset` |
| `L` | The worst network latency | `max_latency` |
| `eps` | The clock offset between the hosts | `clock_error` |
| `X` | The worst execution time of the sending reaction | `max_exec` |
| `W_send` | The largest STP offset of the sending federate's own decentralized inputs | computed |

`max_latency`, `clock_error` and `max_exec` are optional keys of an `after_overrides`
entry. Generation refuses a link that breaks the inequality and names every number:

```text
ERROR: budget check refused: link 'pub.data -> sub.data' violates d + W >= L + eps + X + W_send: ...
short by 1000000 ns
```

A link with some but not all three keys is refused too. A link with none is reported as
`WARNING: ... declares no budget` and not checked. Under centralized coordination the
three keys are refused, because the RTI grants tags there.

### Example

```bash
docker compose --profile federation run --rm lf-build-federated-decentralized
docker compose --profile federation run --rm lf-pubsub-federated-decentralized
```

The build uses `packages/src/pubsub_example/federation.yaml`, which sets
`coordination: decentralized` and `stp_offset: 1usec` on the one cross-federate link.

## Limits { #known-limitations }

- **No fast mode.** A federation must run in real time. In
  [fast mode](simulation.md#fast-mode) a publisher federate runs ahead of its subscriber
  without bound, and its messages end `TIMED_OUT` once the subscriber's buffer for the
  edge is full. With `pubsub_example` and `--timeout "2 sec"`, the subscriber hears 2
  of 4 messages.
- **No recovery from a failed federate.** When one federate stalls or dies, the
  federation stalls. Restart the whole federation.
- **Long node names can break a federated build.** lfc cuts generated C names to 40
  characters. When a federate's wrapper and its node end in the same long name, the C
  compile fails (`_te__..._self was not declared`). Keep the namespace plus node name
  short: `action_example/cancel_client` works, `action_example/action_cancel_client`
  does not.
- **No physical connections** (`~>`) between federates. Every cross-federate link is a
  logical `->` with an `after` delay.
- **A Reentrant callback group** does not run one callback in parallel with itself,
  across federates as in one process (see
  [Callback groups](change-your-code.md#callback-groups)).
- **Actions.** Every action feedback publish and result send happens in an LF reaction,
  and the receiving reaction takes exactly that many messages, each with a bounded
  wait. A message that does not arrive is traced as `LOST`. Across federates every
  action channel uses the link's delay. Action feedback is not an admitted edge,
  because rcl returns no sequence number for feedback. A server that sends from its own
  thread is refused with [RCLLF-H011](../reference/diagnostic-codes.md#rcllf-h011). An
  action server with only outside clients runs at the tags at which requests arrive. A
  server whose action has clients both inside and outside the system takes no goal from
  the outside client.
- **Loss detection between federates.** A cross-federate edge that
  [admission](../guarantees/delivery.md#when-it-applies) refuses detects no loss. An edge is
  admitted at every `after` of 0 or more. Admission covers relay publishers and
  decentralized edges, except a decentralized edge into a BoundedNearestToAnchor input.
  Between two hosts without a declared clock bound, the receiver refuses the other
  host's records at the first record.
- **The flush sender** is used under decentralized coordination or with
  [`RCLLF_XFED_FLUSH=1`](../reference/environment-variables.md). It
  carries one COMPLETE number per time in its flush message, and a lost flush message
  is reported as `CONTROL_FAILURE`. Flush edges, among them a decentralized edge with
  an `after` above 0, are admitted, except at an `after` of 1 ns (`xfed_flush_min`).
- **Microsteps on a legacy link.** A legacy cross-federate link written at a third
  microstep of one time exits instead of merging. Under decentralized coordination it
  exits at its second microstep of one time, since the receiver judges that second
  message tardy and moves or drops it.
- **Tested systems:** `pubsub_example` (two federates, per node, centralized and
  decentralized), `service_example` and `action_example` (two federates, per node).

## Generated output

A federation is N+1 colcon packages under `packages/lf-generated/`. For
`pubsub_example` with `--federate per-node`:

```
lf-generated/
├── lf_generated_pubsub_example_bringup_federated/          # coordinator package
│   ├── CMakeLists.txt                       # runs lfc, builds the federate binaries
│   ├── lf/
│   │   ├── Bringup_federated.lf             # top-level federated reactor
│   │   ├── publisher_node/PublisherNodeSystem.lf
│   │   └── subscriber_node/SubscriberNodeSystem.lf
│   └── launch/lf_bringup_federated.launch.py   # starts the RTI and all federates
├── lf_generated_pubsub_example_bringup_federated_publisher_node/
│   ├── system.json                          # only this federate's nodes
│   └── launch/lf_publishernodesystem.launch.py
└── lf_generated_pubsub_example_bringup_federated_subscriber_node/
    └── ...
```

The coordinator package builds one binary per federate, named `federate__<name>`. A
per-federate package holds the launch file and the configuration and starts the
coordinator's binary.

## Exit codes

| Code | Process | Meaning |
|---|---|---|
| 0 | federate, RTI | Clean end. |
| 1 | federate | A fatal error, for example a reader QoS that rcllf refuses, or no RTI accepted the federate within one minute. A SIGINT or SIGTERM during startup, before the federate connects to the RTI, exits 1 too. |
| 1 | RTI | A federate reported an error. |
| 2 | RTI | The RTI got SIGINT itself. The guard in the generated launch file prevents this. |
| 2 | federate | The federate got SIGINT while it connected to the RTI, before it joined the federation. |
| 3 | federate | rcllf refused to start or found a broken run: an endpoint match warm-up or peer check timed out, a peer was lost, or the end-of-run check failed (`burst_exceeded`, `worker_lag_exceeded`, `complete_accounting`, `local_undelivered`). A refused external input, stamp anchor or synchronizer input exits 3 too. |
| 4 | RTI guard | A federate's connection closed before it resigned, although the RTI ended with 0. |
| 124 | federate | The startup bound ([`RCLLF_STARTUP_TIMEOUT_MS`](../reference/environment-variables.md#rcllf_startup_timeout_ms)) or the stop bound expired. A Compose federate service whose `FED_TIMEOUT` fired exits 124 too. |
| 128 + N | any | Killed by signal N. |

`ros2 lf launch` reports a federate that exited with a code other than 0 as
`rcllf: federate <name> exited <code>, the run failed`.

## Troubleshooting

**A federate prints `Connected to localhost:15045` and then nothing happens.**
The RTI waits for the other federates. Start them. A federate service without an RTI
ends after `FED_TIMEOUT` seconds.

**A federate repeats `Writing to socket ... failed. Broken pipe`.**
Its connection to the RTI broke, usually because the RTI exited. Restart the RTI before
the next run.

**A federate exits 1 with `Failed to join the federation through the RTI at <host>:<port> within 60000000000 ns: <reason>`.**
The federate tried the RTI once every 500 ms for one minute. `the RTI belongs to another
federation` means the RTI on that port runs with another `FEDERATION_ID`, often a run
that is still alive: stop it, or give each federation its own RTI port. `the RTI rejected
the federate` means the RTI does not accept the federate's ID: a federate with that ID is
already connected, or the ID is beyond the RTI's federate count (`-n`).

**The RTI logs `FATAL ERROR: Failed to bind the socket. Port ... is not available`, and every federate exits 1.**
Another process holds the RTI port
([Troubleshooting](troubleshooting.md#rti-port-is-not-available-every-federate-exits-1)).

**The RTI logs `WARNING: Failed to accept the socket. Resource temporarily unavailable. Trying again.`**
The RTI's listening socket has a 10 s receive timeout, so the warning appears once per
10 s in which no federate connects, also while the federation runs. The RTI keeps
waiting for a federate that starts late.

**A federate exits 3 with `startup refused ... check peer_check ... after 5000 ms`.**
A cross-federate edge did not see its peer federate within
`RCLLF_DISCOVERY_TIMEOUT_MS`. Start the federates within that window, or raise the
variable for a launch with many federates. A publisher or subscription that a lifecycle
node creates in a lifecycle callback does not exist before logical time 0, so the check
skips its edge and logs `skips its peer check`.

**A federate exits 3 with `match warm-up (startup): startup refused: topic '...': the local publisher matched 0 of 1 readers within 5000 ms`.**
DDS did not match a cross-federate endpoint in time
([Endpoint match warm-up](#endpoint-match-warm-up)). Check that the peer federate runs
with the same `ROS_DOMAIN_ID` and discovery range, or raise `RCLLF_MATCH_WARMUP_MS`
when the federates start far apart.

**The subscriber exits 3 with `complete_accounting` after an LF timeout.**
The federation was generated by a `colcon lf` older than this release, whose publisher
counted a message sent at the stop tag as dropped. Generate it again.

**Ctrl-C does not stop a federate service.**
The federate services use `init: true` and `timeout --foreground`, so Ctrl-C reaches
the federate. Ctrl-Z suspends it instead, and the container then looks frozen.

**The RTI exits before the federation runs.**
The RTI serves one run. Once the federation ends or a federate disconnects, it exits.
Restart it before each run
(`docker compose --profile federation down rti && docker compose --profile federation up -d rti`),
or use `lf-pubsub-federated`, which starts its own RTI.

## Next steps

- [Record and analyze a trace](inspect.md#recording-a-trace): measure the latency of a
  federated run.
- [Message delivery](../guarantees/delivery.md): what a federate's callbacks see when a
  message from another federate is late.
