# execution.yaml

`execution.yaml` sets how a generated system runs: delays, worker threads, timer
offsets, per-subscription settings, acknowledged hazards and external topics. Every
key has its scope, type, default, meaning and an example.
[Configure Execution](../guides/configure-execution.md) starts from the behavior you
want and names the key for it.

## The files { #the-two-file-model }

| File | Written by | Read by |
|---|---|---|
| `lf-analysis/{package}/{launch_stem}/config/execution.yaml` | You. `colcon lf-configure` creates it once | `colcon lf-generate`, as the user file |
| `lf-analysis/{package}/{launch_stem}/config/execution.reference.yaml` | `colcon lf-configure`, in full on every run | No tool |
| `<package>/lf/<launch stem>.execution.yaml` | The package author, in the package source | `colcon lf-generate`, as the package file |

- `execution.yaml` is sparse. A key that is present is set, and a key that is absent is
  inherited from a wider scope. As created it holds a `schema_version`, empty blocks
  and a comment that points to the reference file.
- Only `colcon lf-configure --interactive` rewrites an existing `execution.yaml`.
  `colcon lf-analyze` and every other step leave it as it is.
- `execution.reference.yaml` lists every node and every subscription of the system,
  the value each key has for it, and one line per key on what it does. Copy node and
  topic keys from it.
- Without any file the built-in defaults apply.
- A malformed file (bad YAML, an unknown key, a wrong `schema_version`) is an error and
  stops the run. It never falls back to the defaults.
- The `<launch stem>` is the launch file name without `.launch.py`, `.launch.xml` or
  `.launch.yaml`, the name `colcon lf-analyze` gives the analysis directory.

### Layers

Four layers apply, lowest first:

```
built-in  <  package lf/<launch stem>.execution.yaml  <  user file  <  env var
```

- The package file uses the same schema as the user file. Settings that belong to the
  package source, above all [`external_topics`](#external_topics), go there, so every
  workspace that builds the package gets them.
- The user file is `config/execution.yaml` in the analysis directory, or the file
  given with `colcon lf-generate --exec-config`. An `--exec-config` file replaces the
  analysis directory's file and still sits over the package file.
- The env vars are read at startup and change only `take_mode` and `maxwait_ms`
  ([Overrides for one run](#env-var-overrides)).
- Each file is validated on its own, so an error names the file it is in.
- The files merge value by value. A value the user file sets wins over the same value
  in the package file, and every value the user file leaves unset comes from the
  package file. `nodes: {my_node: {maxwait_ms: 400}}` in the user file keeps the
  package's `timers:` for that node.
- `external_topics` and `acknowledged_hazards` are the union of both files.
- [Scope precedence](#precedence-per-key-not-per-block) applies after the merge, so a
  narrower scope wins even from a lower layer. A `maxwait_ms` the package sets under
  `subscriptions:` beats one the user file sets under `defaults:` or `nodes:` for that
  subscription. To override it, set the same subscription key in the user file.
- `colcon lf-configure --show` prints the layer and scope of every resolved value.

## Schema (v1)

The values under `defaults:` are the built-in defaults. A commented key has no
built-in value, and the line shows an example. The entries under `nodes:` and
`subscriptions:` are examples.

```yaml
schema_version: 1
defaults:                         # every node and subscription
  take_mode: skip                 # skip | block
  maxwait_ms: 100                 # int > 0, how long a take waits (skip and block)
  # after_delay: "1 msec"         # LF time literal, defaults only; unset means 0
  auto_transition: true           # drive lifecycle nodes to active before binding
  # workers: 2                    # LF worker threads, defaults only; unset lets the runtime pick
  reaction_order: timers_first    # or subscriptions_first
  ingress_capacity: 8             # stored service requests per node
  # max_publishes_per_invocation: 1   # burst bound k; unset uses the analyzer's bound
  # max_worker_lag_ms: 200        # worker lag bound L, defaults only; unset derives it
  reader_depth: 8                 # reader depth of an admitted edge
  join: blocking                  # or deferred
  require_admitted: false         # defaults only
  control_failure_policy: report_continue  # or stop, defaults only
nodes:
  /robot_1/subscriber_node:       # node key, as in system.json
    maxwait_ms: 250
  /robot_1/lifecycle_node:
    auto_transition: false
  /robot_1/timer_node:
    timers:                       # per timer, keyed by its callback name
      timer_callback:
        offset: "2 msec"          # first tick, >= 0
        period: "5 msec"          # > 0, the period the code creates the timer with
  /robot_1/acq_sampler:
    tf2:                          # the tf2 lookups of the node
      wait_bound: "125 msec"
      on_timeout: failure         # reject | failure | fallback:<name>
subscriptions:
  /robot_1/subscriber_node:
    sensor_data:                  # topic key, as in system.json
      take_mode: block
      min_input_period_ms: 10
acknowledged_hazards: []          # hazard codes the team accepts
external_topics: []               # topics fed from outside the system
connections: {}                   # per-link after-delays with a reason
publishers: {}                    # per-publisher output deadline
```

`schema_version` is `1`, the only version. A file without the key is read as
version 1.

## Scopes and their precedence { #precedence-per-key-not-per-block }

Policy keys have three scopes, `defaults`, `nodes` and `subscriptions`. Precedence
resolves one policy key at a time, lowest first:

```
built-in default  <  defaults:  <  nodes:  <  subscriptions:  <  env var
```

In the schema example, the `sensor_data` subscription of `/robot_1/subscriber_node`
resolves to:

| Key | Value | From |
|---|---|---|
| `take_mode` | `block` | `subscriptions:` |
| `maxwait_ms` | `250` | `nodes:`, since the subscription scope does not set it |

Each key falls back through the scopes on its own: `take_mode` at the subscription
scope leaves `maxwait_ms` to the wider scopes. A key set at a scope it is not valid
for is an error.

## Key names for nodes and topics { #canonical-key-forms }

Node keys and topic keys match `system.json`: the keys of its `nodes` and the `topic`
field of each subscription. `execution.reference.yaml` lists them.

Keys match by runtime name, the name rclcpp gives the node or topic when the program
runs. The same rule holds in `nodes:`, `subscriptions:` and `publishers:`:

- A node key names the node with the same fully qualified name, so `controller` and
  `/controller` are one node.
- A topic key names the topic that resolves to the same name for that node. `/scan`
  stays as written, `scan` is joined to the node's namespace, and `~/scan` to the
  node's full name. Write the topic as the node's code spells it, before launch
  remappings.
- For a node in the root namespace `sensor_data` and `/sensor_data` are one topic. For
  a node in `/robot` they are two, `/robot/sensor_data` and `/sensor_data`.
- Two keys of one section that resolve to one name (`controller:` and `/controller:`)
  are refused with an error that names both spellings.
- A key that matches nothing is an error that names the key, the name it resolves to
  and the node's topics. This includes the entry of a node that was renamed or a
  subscription that was removed since the file was written.

## Policy keys

A *generation* key is built into the generated program, so a change needs a
regeneration. A *runtime* key is written to `exec_config.json` and read at startup.

| Key | Scopes | Type and values | Default | Applied at | Effect |
|---|---|---|---|---|---|
| [`take_mode`](#take_mode-and-maxwait_ms) | all | `skip` or `block` | `skip` | runtime | Whether a take waits for a message whose write count is unknown. |
| [`maxwait_ms`](#take_mode-and-maxwait_ms) | all | int > 0 | `100` | runtime | How long a take waits for its message. Alias `take_timeout_ms`. |
| [`after_delay`](#the-after-delay-default) | defaults | LF time literal | unset (0) | generation | Default logical delay on connections. |
| [`auto_transition`](#lifecycle-auto-transition) | defaults, nodes | YAML bool | `true` | generation | Drive lifecycle nodes to `active` before binding. |
| [`workers`](#workers) | defaults | int > 0 | unset (the runtime picks) | generation | Number of LF worker threads. |
| [`reaction_order`](#reaction-order-at-one-tag) | defaults, nodes | `timers_first` or `subscriptions_first` | `timers_first` | generation | Which callbacks of a node run first at one tag. |
| [`ingress_capacity`](#ingress-capacity) | defaults, nodes | int > 0 | `8` | generation | Service requests one node may hold stored. |
| [`max_publishes_per_invocation`](#correspondence-bounds) | defaults, nodes | int > 0 | unset (analyzer bound) | generation | Burst bound k of publication correspondence. |
| [`max_worker_lag_ms`](#correspondence-bounds) | defaults | int > 0 | unset (2 × the largest admitted timeout) | generation | Worker lag bound L. |
| [`reader_depth`](#correspondence-bounds) | all | int > 0 | `8` | generation | KEEP_LAST depth of the reader of an admitted edge. |
| [`min_input_period_ms`](#correspondence-bounds) | all | number, 0.000001 (1 ns) or more | unset | generation | Shortest gap between two messages on a subscription. |
| [`join`](#correspondence-bounds) | all | `blocking` or `deferred` | `blocking` | generation | How an admitted edge waits for its sample. |
| [`cutoff_anchor`](#correspondence-bounds) | all | `tag` | `tag` | generation | Kept for old files. `tag` is the only value. |
| [`require_admitted`](#correspondence-bounds) | defaults | YAML bool | `false` | generation | Refuse generation when any topic edge is not admitted. |
| [`control_failure_policy`](#control-failure-policy) | defaults | `report_continue` or `stop` | `report_continue` | generation | What a federate does when a COMPLETE record is missing. |
| [`stamp_provenance`](#stamp_provenance-and-max_stamp_lag) | subscriptions | `lf_clock` or `declared:<text>` | unset | generation | Where the stamps of a synchronizer input come from. |
| [`max_stamp_lag`](#stamp_provenance-and-max_stamp_lag) | subscriptions | LF time literal, 0 or more | unset | generation | Largest gap between the publish tag and the header stamp of a synchronizer input. |

The other keys are [`timers`](#timer-start-offsets-and-periods) and [`tf2`](#tf2)
under a node, and the top-level keys [`acknowledged_hazards`](#acknowledged_hazards),
[`external_topics`](#external_topics), [`connections`](#per-connection-after-delays)
and [`publishers`](#publishers-output-deadline).

Services and actions have no policy keys. `take_mode` and `maxwait_ms` apply to
subscriptions only.

### `take_mode` and `maxwait_ms`

A subscription reaction takes its message from the reader when it runs. If the
message has not arrived yet, `maxwait_ms` bounds how long the take waits for it:

- In both modes a take waits up to `maxwait_ms` for a message its trigger counted.
- When the write count is unknown, `skip` gives up at once and `block` still waits up
  to `maxwait_ms`. The count is unknown at run time for a program generated with
  [`RCLLF_COUNT_PUBLISHES=0`](environment-variables.md#rcllf_count_publishes) and for
  a publisher outside any reaction. The generator cannot see that per edge, so it does
  not warn.
- The join of an [admitted edge](#correspondence-bounds) also waits up to
  `maxwait_ms`.
- A message that has not arrived by then is reported
  [missing](../guarantees/delivery.md).
- The take of an [`external_topics`](#external_topics) subscription never waits.
  `maxwait_ms` is inert there, and `colcon lf-generate` warns when it is set. A
  `take_mode` that resolves to `block` for such a subscription is refused at
  generation.

```yaml
subscriptions:
  subscriber_node:
    sensor_data:
      take_mode: block
      maxwait_ms: 50
```

#### `maxwait_ms` and its alias

Older files spell `maxwait_ms` as `take_timeout_ms`, and that name stays accepted at
every scope and in every layer. Both names set one value: a user file's `maxwait_ms`
overrides a package file's `take_timeout_ms` and the reverse. One scope that sets both
to the same value loads with a warning to keep only `maxwait_ms`. Set to different
values it is an error:

```text
execution.yaml: defaults: 'maxwait_ms' and its alias 'take_timeout_ms' are both set with different values (maxwait_ms: 200, take_timeout_ms: 100); keep only 'maxwait_ms'
```

Generated files use the name `take_timeout_ms`: the `exec_config.json` table, the
`colcon lf-configure --show` listing and the run records.

#### `block` and wall-clock timing { #the-block-timing-footgun }

`take_mode: block` changes when callbacks run in wall-clock time. It changes no tag.

!!! danger "A block on one subscription can hold the whole tag"
    Reactions at one tag run in a fixed order (see
    [The order of callbacks](../guarantees/index.md#three-kinds-of-determinism)).
    When a reaction early in that order waits under `take_mode: block`, every reaction
    after it at that tag waits too, up to the full `maxwait_ms` of wall-clock time. One
    subscription with a long timeout can hold reactions that have nothing to do with
    it.

A message that arrives after the timeout is dropped and reported, and never delivered
at a later tag. This holds in one process and between federates whose link carries the
writer's write count. Three cases fall back to the count rule with a `WARN` that names
the edge and the reason:

- a link that lost those records;
- a program generated with `RCLLF_COUNT_PUBLISHES=0`;
- a topic whose publisher count the analysis cannot prove exact, for example a
  publisher name built at run time, or a publisher created outside the constructor or
  only on some paths.

#### Overrides for one run { #env-var-overrides }

[`RCLLF_TAKE_MODE`](environment-variables.md#rcllf_take_mode) and
[`RCLLF_MAXWAIT_MS`](environment-variables.md#rcllf_maxwait_ms) sit
above every scope, and each overrides only its own key, for every subscription. To
target one subscription, use the file.

- `RCLLF_TAKE_TIMEOUT_MS` is the alias of `RCLLF_MAXWAIT_MS`. An empty variable
  counts as unset. Both set to different values refuse the override, and the runtime
  logs one `WARN` that names both.
- `RCLLF_MAXWAIT_MS` does not change the timeout of an admitted edge, which is fixed
  at generation. Set `maxwait_ms` in the file and regenerate instead.
- Neither applies to an `external_topics` subscription.
- If an env var changes any resolved entry, the runtime logs one `WARN` that counts the
  subscription entries. The defaults entry is reported apart:

```text
[WARN] [rcllf_binding]: RCLLF_TAKE_MODE=skip overrides take_mode for 1 of 1 configured subscription(s), not for the defaults, which already match
```

In the Docker Compose services a `RCLLF_MAXWAIT_MS` set on the host also sets the
alias, so the two never disagree. `docker compose run -e RCLLF_MAXWAIT_MS=N` reaches
the container next to the alias's default of 100, so pass both variables there.

### `after_delay` { #the-after-delay-default }

`after_delay` sets the default
[delay d](../guarantees/index.md#why-after-delays-are-a-let-style-contract-not-a-latency-measurement)
of the generated connections. `colcon lf-generate --after-delay` sets the same value
for one run. With d = 0, the default, an admitted edge inside one process runs the
subscriber at the publication tag, and an `after 0` link (a cross-federate one, or one
that is not admitted) runs it one microstep later.

```yaml
defaults:
  after_delay: "1 msec"
```

`after_delay` is a `defaults` key only, because the delay is resolved at generation,
before any per-instance configuration exists. It never appears in `exec_config.json`.
The delay of one link is the first of these that is set:

1. a [`connections:`](#per-connection-after-delays) entry for the sender -> receiver pair
2. a `connections:` entry for the link's name
3. a per-link `after_delay_ns` in `system.json`
4. an explicit `--after-delay` flag
5. `defaults.after_delay`
6. the built-in `0`

### `auto_transition` { #lifecycle-auto-transition }

With `true`, the generated program drives a managed lifecycle node to `active` before
binding, so the publishers the node creates in `on_configure` and the timers it
creates in `on_activate` exist when binding looks for them. It drives only the
transitions that are missing. The key has no effect on a plain `rclcpp::Node`.

With `false` the node stays idle until an in-process supervisor or
`ros2 lifecycle set` activates it, and none of its callbacks run before that.
Generation warns by name for every node that opts out.

```yaml
nodes:
  lifecycle_node:
    auto_transition: false
```

The value must be a real YAML boolean. `"false"` is a string and is refused. A
transition at run time takes effect by the rules in
[Lifecycle nodes](../guides/change-your-code.md#lifecycle-nodes).

### `workers`

`workers` sets the LF `workers` target property, the number of worker threads of the
generated program. Unset, reactor-c picks the smaller of the host's core count and the
breadth of the reaction graph. One worker runs every reaction of a tag in turn.

Idle workers wait on a stack. When reactions of a tag become ready, the runtime wakes the
workers that went idle last, one per ready reaction beyond the first. A program whose tags
run few reactions at once therefore stays on few workers and few cores, whatever the
worker count.

Reactions that run at the same time still go to different workers and cores. On a host
whose CPU frequency follows load (the `schedutil` governor, for example), each of those
cores is busy only part of the time, runs at a lower clock, and the same callbacks take
longer. If a program falls behind physical time with the default worker count and keeps
up with a smaller one, set `workers` to the smaller count.

```yaml
defaults:
  workers: 2
```

The analyzed root launch file can set it too. A
`DeclareLaunchArgument('rcllf_workers', default_value='<n>')` gives the program
`workers: <n>`. A stock `ros2 launch` ignores the argument. The default must be an
integer above zero, and a different `workers` in `execution.yaml` is an error. A
reactor-c `-w N` in [`RCLLF_LF_ARGS`](environment-variables.md#rcllf_lf_args)
overrides both for one run.

### `reaction_order` { #reaction-order-at-one-tag }

LF orders the reactions of one tag along the connections between them. Declaration
order inside a reactor decides only among reactions that no connection orders. A timer
and a subscription of the same node that fire at the same tag are such a pair.
`reaction_order` sets which group the generator declares first:

| Value | Order in the node's reactor |
|---|---|
| `timers_first` (default) | Timer reactions, then subscription reactions. A timer sees the state before the messages of its own tag. |
| `subscriptions_first` | Subscription reactions, then timer reactions. A timer sees the messages of its own tag. |

```yaml
nodes:
  /fusion_ties_consumer:
    reaction_order: subscriptions_first
```

The default was `subscriptions_first` in versions before v0.1.0. A node key that is
not in `system.json`, or any other value, is an error. `resolved_model.json` records
the value per node as `node:<node>#reaction_order`.

The key leaves these orders as they are:

- Source order within each group.
- A timer callback that also sends a service request or an action goal. Its reaction
  is a sender reaction and stays with the subscriptions in both orders.
- Egress flush reactions (declared first), service and action server reactions
  (declared after the callbacks), and the shutdown close of a correspondence edge
  (declared last).
- Callbacks in a Reentrant callback group. Each gets its own sub-reactor. Callbacks of
  one MutuallyExclusive group, the default group included, follow the key.
- Reactions linked by a connection.

The key can decide whether a zero-delay feedback loop is accepted. A subscription
reaches its node's outputs at its tag only through the reactions declared at or after
it. So a latch declared after the publishing timer (`timers_first`) breaks a loop, and
the same latch under `subscriptions_first` closes a causality loop, which
`colcon lf-generate` refuses with the loop's links named. A delay d > 0 on one link
breaks the loop.

### `ingress_capacity` { #ingress-capacity }

A binding thread takes each node's parameter, lifecycle and type description service
requests and stores them until an LF worker runs them. `ingress_capacity` is how many
one node may hold stored at once. A request that arrives while the node holds that many
is refused at once with a warning that names the node, and a mutating request
(`set_parameters`, `change_state`) gets a failure reply with the reason `overflow`, so
`ros2 param set` fails fast instead of timing out.

```yaml
nodes:
  /robot_1/config_node:
    ingress_capacity: 2
```

### Keys for publication correspondence { #correspondence-bounds }

A topic edge gets [publication correspondence](../guarantees/delivery.md) (every published
sample is matched to exactly one dispatch, or reported lost) only when its bounds are
known at generation. The analyzer proves the burst bound k where it can. These keys
supply what it cannot prove:

| Key | Meaning |
|---|---|
| `max_publishes_per_invocation` | Burst bound k. A callback of the node publishes at most k samples per invocation on any one topic. Overrides the analyzer's bound. |
| `max_worker_lag_ms` | Worker lag bound L, how far wall-clock time may run ahead of a drain's tag. Unset, L is twice the largest timeout of an admitted edge, where a relay edge adds its upstream timeout. A value below that timeout is an error. |
| `reader_depth` | KEEP_LAST depth of the reader of an admitted edge. An edge whose k exceeds it is refused. |
| `join` | `blocking` dispatches at publish tag + d and waits for an absent sample up to its cutoff, which holds the rest of the program. `deferred` dispatches at publish tag + d + T and never waits, and delivers only a sample taken before that tag. `deferred` is an error on a self edge and on an edge inside one federate. |
| `cutoff_anchor` | `tag`, the only value. The [cutoff](../guarantees/delivery.md) counts from the publication's tag. The old value `sender_start` is an error. |
| `min_input_period_ms` | Shortest gap between two messages on a subscription fed from outside the admitted edges. Bounds the rate of a callback that publishes on an admitted edge. When it sizes a bound it is checked at run time: the first violation logs `rcllf_input_period: first violation` with both samples, and shutdown logs `rcllf_input_period: ... violations=N`. |
| `require_admitted` | `true` makes any refused topic edge a generation error that names each edge and its reason. With it set, a `min_input_period_ms` that sizes no bound is an error too. |

```yaml
defaults:
  require_admitted: true
  max_worker_lag_ms: 400
nodes:
  corr_publisher:                # publishes in a loop, at most 3 per tick
    max_publishes_per_invocation: 3
subscriptions:
  corr_ping_echo:
    /corr/pong:                  # fed by a feedback cycle, at most every 200 ms
      min_input_period_ms: 200
  controller:
    /fused/range:                # an admitted edge between two federates
      join: deferred
      reader_depth: 16
```

Here d is the edge's after delay and T its `maxwait_ms`. Without a declaration, k is
the number of publish call sites of the callback on the edge's topic, following calls
to member functions of the node class. A site inside a loop or a lambda, a `goto`, a
recursive call or a publish on a publisher it cannot name leaves k unproven. A
subscription's deadline handler counts toward its callback. A publish the analyzer
misses is still caught at run time, as `burst_exceeded` at the end of the run.

From these the generator sizes each admitted edge, with N(W) the most publications the
edge can see in any window of length W:

| Edge | `burst` | `carrier` | `retain` |
|---|---|---|---|
| inside one federate | k | N(d) | N(d + L) + 1 |
| cross-federate, `blocking` | k | N(d) | N(d + L + T) + 1 |
| `deferred` | k | N(d + T) | N(d + T + L + T) + 1 |

A timer with period P runs floor(W / P) + 1 times in W. For example, a timer at 200 ms
with one publish per tick (k 1), d 1 ms and the default `maxwait_ms` of 100 gives
L 200 ms, so retain N(201 ms) + 1 = 3, carrier N(1 ms) = 1 and burst 1.

- The trace manifest lists the values and their inputs per edge under `bounds`.
- More than `burst` records in one reaction fails the run at shutdown with
  `burst_exceeded` (exit code 3).
- An admitted edge's `maxwait_ms` is fixed at generation, so
  [`RCLLF_MAXWAIT_MS`](environment-variables.md#rcllf_maxwait_ms) does not change
  it.
- A bound that does not fit its 32-bit or 64-bit field stops generation with an error
  that names the edge and the field.
- The reader depth makes a loss visible and cannot prevent one. If more samples arrive
  between two takes than the depth holds, DDS overwrites the oldest, and the
  overwritten sample is reported LOST.

**Timeouts on a cycle through a federation link.** On an admitted cycle through a
federation link, the T of a `blocking` edge is at most the smallest T + d of the
admitted edges that leave its subscriber's federate toward the cycle. A loss on a
`blocking` cross-federate edge x holds its subscriber's federate F until x's cutoff,
t + d_x + T_x. What F publishes then on an admitted edge y leaves F at t + T_x or
later, and y's cutoff is t + d_y + T_y. With T_x > T_y + d_y, one loss on x makes y's
samples miss their cutoff too. Generation warns and names both edges when the rule is
broken. A `deferred` edge never holds its federate and is exempt.

An edge whose bounds are unknown is not admitted. The reason is in
`correspondence.json` and the manifest:

| Reason | Cause |
|---|---|
| `burst_unbounded` | A publishing callback has no proven bound and the node declares no `max_publishes_per_invocation`. |
| `unsupported_api` | The node publishes a serialized message, which the binding cannot match to a sample. |
| `period_unknown` | A publishing timer has no known period, or one below 1 ns or beyond the int64 nanosecond range. |
| `rate_unbounded` | A publishing callback is fed by a refused edge, by a publisher outside the system, or by a feedback cycle, and its subscription declares no `min_input_period_ms`. |
| `reader_depth_below_burst` | k exceeds the edge's `reader_depth`. |
| `carrier_unsized` | The bound came out as zero (defensive, not expected). |

Refusing one edge can make edges downstream of it `rate_unbounded`, so refusal repeats
until nothing changes.

### `control_failure_policy` { #control-failure-policy }

Every activation of a reaction that published on a cross-federate edge sends one
COMPLETE record for its tag, which lists what it published there. The records carry a
sequence number per edge. A gap in the numbers is a CONTROL_FAILURE, because the
receiver cannot tell what the missing activation published. `control_failure_policy`
sets what the receiving federate does:

| Value | Effect |
|---|---|
| `report_continue` (default) | Log and trace it, fail the reconcile at the end of the run, keep running. |
| `stop` | The same report, then request an LF stop at once. |

```yaml
defaults:
  control_failure_policy: stop
```

Two cases have no later number to expose them and still end as a CONTROL_FAILURE:

- **A lost last record.** The end-of-run check compares the receiver's last number
  with the count the sender says landed by the stop tag.
- **A sender that stalls.** Under centralized coordination the receiver then sees its
  logical time stand still. A subscriber federate with a timer reports
  `CONTROL_FAILURE stall` once per episode in which its tag does not change for longer
  than W, the longest timer period of the federate plus d + T of every incoming
  cross-federate edge plus the worker lag bound L. The watchdog is off without a timer,
  with an infinite T, and in fast mode.

### `stamp_provenance` and `max_stamp_lag`

Both keys belong to one input of a
[`BoundedNearestToAnchor` synchronizer](../guides/synchronizers-and-tf2.md) and are
set under `subscriptions:`. `stamp_provenance` says where the header stamps of the
input come from: `lf_clock` for a publisher that stamps with the logical clock, or
`declared:<text>` for a source you vouch for. `max_stamp_lag` is the largest gap
between the publish tag and the header stamp.

```yaml
subscriptions:
  bna_fusion:
    /bna/anchor:
      stamp_provenance: lf_clock
      max_stamp_lag: "0 msec"
```

## `timers` { #timer-start-offsets-and-periods }

`nodes.<node>.timers` sets the start offset, the period, or both, per timer. Without
an entry every timer ticks first one period after the LF start tag, as a stock ROS 2
timer ticks first one period after its creation: the analyzer sets the start offset to
the period it read from the source.

```yaml
nodes:
  timer_node:
    timers:
      timer_callback:           # the timer's callback name
        offset: "1500 msec"     # first tick at start tag + 1.5 s
```

| Key | Type | Default | Meaning |
|---|---|---|---|
| `offset` | LF time literal, 0 or more | one period | Time of the first tick after the start tag. |
| `period` | LF time literal above 0 | the period the analyzer read | The period the node's code creates the timer with. |
| `offset_runtime` | YAML bool | `false` | Take the offset when the program starts. See [Offsets set at program start](#offsets-set-at-program-start). |

- The key under `timers:` is the timer's callback name, as listed in
  `execution.reference.yaml`. Timers that share one callback name share the entry.
- LF time literals are written as `"17 msec"`, `"500 usec"` or `0`. An entry needs at
  least one of the three keys. Any other key is an error.
- With `offset: 0` the timer ticks first at the start tag. An offset longer than one
  period acts as a start delay.
- A `period` without an `offset` moves the offset with it, so the first tick stays one
  period after the start tag.
- `period` states the period for a timer whose period the analyzer cannot read (a
  parameter, for example). It does not change the rclcpp timer. At startup the binding
  finds the timer by its exact period and refuses to start if none fits
  (`... has no unbound timer handle in node '...' that fits it`). To run a timer at
  another period, change the period in the node's code.
- A timer name the node does not have is an error that lists the node's timers:
  `no timer named 'tick' on 'timer_node' (known timers: timer_callback)`.
- Timers are set per node. `timers` has no `defaults:` form. The user file merges
  field by field, so a user `offset` keeps the package's `period` of the same timer.
- An offset on a timer whose period the analyzer could not read leaves the period
  unknown. Generation then refuses with [RCLLF-R001](diagnostic-codes.md#rcllf-r001)
  until the entry also sets `period`. An acknowledgement does not lift it.
- The generated `.lf` shows the values, for example
  `timer t_timer_callback(1500 msec, 1000 msec)`. `resolved_model.json` carries one
  `timer:<node>/<callback>#offset` and one `#period` record per timer. A configured
  value has the provenance `explicitly_configured` and names its `execution.yaml`
  entry.

### Offsets set at program start

`offset_runtime: true` builds the timer once and takes its offset when the program
starts, so an offset sweep needs one build:

```yaml
nodes:
  timer_node:
    timers:
      timer_callback:
        offset_runtime: true    # an offset in the entry becomes the default
```

```bash
RCLLF_TIMER_OFFSETS="timer_node/timer_callback=1500 msec" \
  ros2 lf launch timer_example timer_node
```

- The offset becomes a parameter of the main reactor (or of the federated reactor),
  named `<node>__t_<callback>_offset`. reactor-c sets it from the program option
  `--<parameter> <n> <unit>` before the start tag, so the run is the same as a build
  with that offset.
- [`RCLLF_TIMER_OFFSETS`](environment-variables.md#rcllf_timer_offsets)
  holds entries `<node>/<timer callback>=<integer> <unit>`, separated by `,` or `;`.
  Units are `nsec`, `usec`, `msec` and `sec` (and `ns`, `us`, `ms`, `s`). In a
  federation each federate takes the entries for its own timers.
- A name that is not a run-time timer of the build is refused at launch:
  `RCLLF_TIMER_OFFSETS: no run-time timer 'timer_node/nope' in this build. Run-time timers: timer_node/timer_callback`.
- Unset, the timer starts at the `offset` of the entry, else one period after the start
  tag.
- The offsets come before
  [`RCLLF_LF_ARGS`](environment-variables.md#rcllf_lf_args) on the
  command line.

## `tf2`

`nodes.<node>.tf2` sets how long the
[tf2 lookups](../guides/synchronizers-and-tf2.md) of the node wait and what happens
when the wait ends without a transform. The keys apply to every
`rcllf_tf2::AcquisitionLookup` of the node and win over its constructor arguments.

| Key | Type | Default | Meaning |
|---|---|---|---|
| `wait_bound` | LF time literal above 0 | the constructor argument | How long a lookup waits for the transform. |
| `on_timeout` | `reject`, `failure` or `fallback:<name>` | the constructor argument | The outcome when the wait ends without a transform. |

```yaml
nodes:
  acq_sampler:
    tf2:
      wait_bound: "125 msec"
      on_timeout: failure
```

Either key alone is allowed. A `tf2` block is an error for a node without an admitted
`AcquisitionLookup`, with an unknown key or with no key, and so is a bound that is 0
or does not parse. A fallback name is printable ASCII without spaces, quotes or
backslashes, and the whole `on_timeout` value is at most 255 characters.

## `acknowledged_hazards`

`acknowledged_hazards` lists the [hazard codes](diagnostic-codes.md) your
team reviewed and accepts for this system. It is the one way to let
`colcon lf-generate` continue past an error-level hazard, and it works code by code,
with no flag that allows all hazards at once.

```yaml
acknowledged_hazards:
  - RCLLF-H003
```

Every acknowledgement is logged at generation with the code and the node and topic it
applies to.

<a id="hazard-diagnostics"></a><a id="rcllf-h000"></a><a id="rcllf-h001"></a><a id="rcllf-h002"></a><a id="rcllf-h003"></a><a id="rcllf-h004"></a><a id="rcllf-h005"></a>
A `system.json` without the `diagnostics` field was analyzed by an older version, and
`colcon lf-generate` asks you to run `colcon lf-analyze` again.

## `external_topics`

`external_topics` lists the [external topics](../guides/external-topics.md), whose messages
come from outside the generated system, such as a sensor driver, `ros2 topic pub` or a
rosbag.

| Form of an entry | Meaning |
|---|---|
| `- /chatter` | A topic name. Each message gets the tag of its arrival. `odom` and `/odom` name the same topic. |
| `- topic: /scan` with `anchor: stamp` | A mapping. Each message gets a tag from its `header.stamp`. |

```yaml
external_topics:
  - /chatter
```

A package declares its external topics in its [package file](#layers). A user file
can add topics and cannot remove those of the package. Validation refuses a value that
is not a list of strings or `topic:` mappings, a name no subscription uses, and a name
some node of the system publishes. `take_mode` and `maxwait_ms` do not act on the
subscription of an external topic.

### Anchoring a topic at `header.stamp`

A `topic:` mapping with `anchor: stamp` gives each message a tag from its
`header.stamp`, or refuses it, by the
[rules in Talk to Nodes Outside rcllf](../guides/external-topics.md#anchoring-a-topic-at-headerstamp):

| Key | Type | Default | Meaning |
|---|---|---|---|
| `topic` | string | required | The topic name. |
| `anchor` | `arrival` or `stamp` | `arrival` | `stamp` anchors each message at its `header.stamp`. `arrival` allows no other key. |
| `delay_ns` | integer, 0 to 2^60 | required with `stamp` | T. A message that arrives after `header.stamp + delay_ns` is refused as `late`. |
| `ingress_reserve_ns` | integer, 0 to 2^60 | `0` | Time for the take and the insert. |
| `grid_ns` | integer, 1 to 2^60 | `1` | Tags are rounded up to this grid. |
| `basis` | text | required with `stamp` | Where the values of `delay_ns`, `ingress_reserve_ns` and `grid_ns` come from. |

```yaml
external_topics:
  - topic: /scan
    anchor: stamp
    delay_ns: 200000000           # T: late when arrival > header.stamp + T
    ingress_reserve_ns: 50000000  # time for the take and the insert (default 0)
    grid_ns: 10000000             # tags rounded up to this grid (default 1)
    basis: measured p99 lateness 83 ms, plus one 100 ms period
```

A user file that gives a `topic:` mapping replaces the package's anchor for that
topic. Two mappings for one topic in one file are an error.

## `connections` { #per-connection-after-delays }

`connections:` gives one link its own delay and states why. An entry is keyed by the
topic, service or action name. `links:` narrows it to one sender -> receiver pair
(publisher -> subscriber, or client -> server):

| Key | Type | Default | Meaning |
|---|---|---|---|
| `after_delay` | LF time literal | required, except on an entry that holds only `links` | The delay of the link. |
| `reason` | `measured`, `budgeted` or `default` | required | Where the value comes from. |
| `source` | text | required with `measured` and `budgeted` | The trace run and statistic of a measured value, or the design budget of a budgeted one. |
| `links` | mapping of `"<sender> -> <receiver>"` to an entry | none | A delay for one pair of the link. |

```yaml
connections:
  /sentry/image:
    after_delay: "400 usec"
    reason: measured
    source: "run <dir>: camera_node timer callback max 390 us"
  /sentry/detections:
    after_delay: "8200 usec"
    reason: measured
    source: "run <dir>: detector_node image callback max 8113 us"
    links:
      "detector_node -> diagnostics_sink_node":
        after_delay: "20 msec"
        reason: budgeted
        source: "diagnostics are logged, not acted on"
```

- A name, pair, reason or time literal the system does not have is an error.
- A connection that is not admitted gets `after <value>`. An
  [admitted edge](#correspondence-bounds) gets the correspondence delay
  `d = <value>`, which also sizes its sequence window. A service link uses the value
  in both directions. An action link uses it on its goal channels. Feedback, result
  and cancel keep 1 msec.
- Cross-federate links keep the delay that federation planning gives them.
- The generated `.lf` carries the reason above each configured connection, for example
  `// after-delay 400 usec: measured (run ...) [execution.yaml:connections./sentry/image]`.
  The resolved model's `link:<src>-><dst>/<name>#after_delay` record carries the value,
  the reason and the entry, so the read-back check compares the configured value with
  the built program.
- A user file entry replaces the package's entry of the same name, and its pairs merge
  pair by pair.

## `publishers` { #publishers-output-deadline }

`publishers:` sets an output deadline per publisher. The deadline says how late after
its tag a publish may leave before it is reported:

| Key | Type | Default | Meaning |
|---|---|---|---|
| `output_deadline_ns` | integer, 0 to 2^60 | required | The largest lateness of a publish that is not reported. |
| `basis` | text | required | Where the number comes from. |

```yaml
publishers:
  /actuation_node:              # node key, as in system.json
    /actuation:                 # a topic the node publishes
      output_deadline_ns: 20000000
      basis: >-
        where the number comes from: a measurement, or a placeholder named as such
```

The node must be in `system.json` and publish the topic from a reaction, otherwise
generation refuses. Keys match by runtime name as in
[Key names for nodes and topics](#canonical-key-forms). A user file entry replaces the
package's entry for the same node and topic.

At run time, immediately before the real publish, the binding compares the lateness
with the bound. The lateness is the wall-clock time minus the logical time. A publish
with `lateness > output_deadline_ns` is late:

- It emits the trace event `actuation_late` and logs, at most ten times per reaction
  and topic,
  `rcllf actuation_late: RID <n> topic '<topic>' tag (<elapsed ns>, <microstep>) published <lateness> ns after its tag, above output_deadline_ns=<bound>; published anyway`.
  With [`RCLLF_TRACE_CALLBACKS=1`](environment-variables.md#rcllf_trace_callbacks)
  every late publish also prints a JSON line.
- **The message is always published, unchanged.** rcllf reports the lateness. It does
  not prevent or shorten it.
- These lines go to the console only, never to `/rosout`.
- At shutdown it logs one summary line per bounded reaction and topic that ran:
  `rcllf output deadline summary: RID <n> topic '<topic>' output_deadline_ns=<bound> checked=<n> late=<n> max_lateness_ns=<ns>`.
- The check is rcllf's own and uses no LF `deadline`, because the handler of an LF
  `deadline` runs instead of the reaction and would drop the message.
- Under `--fast` logical time runs ahead of wall-clock time, so no publish is ever
  late.
- A publish from a thread the callback started has no tag and is not checked.

## Other validation rules

- Unknown keys, wrong types, values out of range or not among the allowed values, and
  an unknown `schema_version` are errors that start with the file path.
- A block key with no value (YAML null, such as `timers:` or `tf2:` with nothing under
  it) counts as absent. This holds for `defaults`, `nodes`, `subscriptions`,
  `external_topics`, `connections`, `publishers`, `acknowledged_hazards`, and a node's
  `timers` and `tf2`. An empty mapping `tf2: {}` is refused. A policy key with no value
  (`maxwait_ms:` alone) is refused as a wrong type.

## `colcon lf-configure` and `--exec-config`

[`colcon lf-configure`](cli.md#colcon-lf-configure) scaffolds, validates and shows the
configuration. `colcon lf` runs it between analyze and generate.

- Every run regenerates `execution.reference.yaml`, creates `execution.yaml` if it is
  missing and validates the files against the model. It never changes an existing
  `execution.yaml`. With `--show` it writes nothing.
- `--package` takes every analysis under `lf-analysis/<name>/` and prints the launch
  stems it matched.
- `--show` prints the resolved values before any env var, the same table that goes
  into `exec_config.json`. Each value names its layer and scope. Then come
  `external_topics` and `acknowledged_hazards` with their layer, then any env var that
  is set. It lists only the runtime keys, with `maxwait_ms` under its resolved name
  `take_timeout_ms`. Check the generation keys in the generated `.lf`.
- `--interactive` walks through `defaults:`, `nodes:` and `subscriptions:` with the
  one-line help of each key, and writes only `execution.yaml`.
- `colcon lf-generate --exec-config path/to/execution.yaml` reads another user file
  for this run, still over the package file. Without the flag it reads the
  `execution.yaml` next to `system.json`.

`--show` for the `subscriber_node` launch file of `pubsub_example`, whose package file
declares an external topic:

```text
--- /workspace/packages/lf-analysis/pubsub_example/subscriber_node/system.json ---
  Resolved effective policy (post-merge, pre-env), each value with its layer:
    defaults:
      take_mode: "skip"  <- built-in
      take_timeout_ms: 100  <- built-in
    SubscriberNode.sensor_data:
      take_mode: "skip"  <- built-in
      take_timeout_ms: 100  <- built-in
    external_topics:
      - /sensor_data  <- package /workspace/packages/src/pubsub_example/lf/subscriber_node.execution.yaml
    acknowledged_hazards: []
```

A value from the user file reads
`<- user <path>/config/execution.yaml (subscriptions)`, with its scope in brackets.

## `exec_config.json` { #binding-keys-and-exec_configjson }

`colcon lf-generate` writes the resolved runtime keys to `exec_config.json`, next to
`system.json` and into the generated package. The generated program reads
[this file](https://github.com/CPS-RWTH/rcllf/blob/main/docs/internals/binding.md) at
startup, and a binding key in it names each node instance.

## Limitations

- **No reconfiguration at run time.** The policy is read once at startup.
- **Binding keys change when a class gets a second instance.** See
  [Binding Internals](https://github.com/CPS-RWTH/rcllf/blob/main/docs/internals/binding.md).
  `execution.yaml` is not affected.
- **QoS policies get no LF meaning.** The
  [hazard checks](../guides/change-your-code.md#publishers-subscriptions) detect a QoS
  setting that conflicts with logical time.
