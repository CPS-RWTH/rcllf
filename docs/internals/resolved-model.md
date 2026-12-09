# Resolved Configuration Model

`colcon lf-generate` writes `resolved_model.json` next to `system.json` and
`exec_config.json`. The file lists every setting that affects the timing of the
generated program: topic names, QoS, timer periods and offsets, parameter values, link
delays and the overrides that `execution.yaml` sets
([Configure Execution](../guides/configure-execution.md)). For each setting it records
the value the generated program uses and where the value came from. Generation stops
when one of the settings it checks has no known value.

Source: `tools/colcon_lf/colcon_lf/resolved_model/` (`model.py` for the schema and
hashing, `resolve.py` for the builder, `__main__.py` for the standalone CLI).

## Shape

The file of `pubsub_example/bringup`, with one of its records:

```json
{
  "schema": "rcllf.resolved_model",
  "schema_version": 1,
  "system": {"name": "bringup", "system_json_schema_version": 3},
  "claim_status": "supported",
  "records": [
    {
      "contract_id": "timer:publisher_node/timer_callback#period",
      "property": "period",
      "subject": {"kind": "timer", "node": "publisher_node", "callback": "timer_callback"},
      "value": 500.0,
      "unit": "ms",
      "domain": "(0,inf)",
      "provenance": "extracted",
      "evidence": "literal period_ms in system.json",
      "compatibility_mode": "preserved"
    }
  ],
  "mutation_channels": {
    "launch_overrides": "resolved",
    "ros_parameter_events": "observable_not_monitored",
    "environment": "not_detectable",
    "direct_field_mutation": "not_detectable"
  },
  "model_hash": "sha256:...",
  "inputs": [{"role": "system_json", "path": "lf-analysis/pubsub_example/bringup/system.json", "sha256": "..."}]
}
```

| Field | Content |
|---|---|
| `claim_status` | `supported` when no record is `unresolved`. `partial` when some records are `unresolved` and none of them is acknowledged with a gated code. `unsupported` when `acknowledged_hazards` lists RCLLF-R001, RCLLF-R002 or RCLLF-H003 for an `unresolved` record |
| `records` | One record per setting, sorted by `contract_id` (`<kind>:<subject path>#<property>`). The id stays the same across configurations |
| `mutation_channels` | The ways a value can change after generation, and whether rcllf sees them |
| `model_hash` | Covers exactly every value, every provenance and `acknowledged_hazards`. A comment-only edit to an input file, or a changed path or timestamp, keeps the hash |
| `inputs` | Every input file with its path and `sha256`. RCLLF-R003 compares them with the files on disk |

## Records

`pubsub_example/bringup` has the records of the first seven rows. The other rows
appear when the system has the feature they describe.

| Record | Value | Source |
|---|---|---|
| `node:<node>#fqn` | the node's fully qualified name | `extracted` from the launch file |
| `node:<node>#reaction_order` | `subscriptions_first` or `timers_first` | policy key, `registry-default:reaction_order` unless set |
| `timer:<node>/<callback>#period`, `#offset` | milliseconds | the analysis, or `execution.yaml` ([below](#the-timer-period-override)) |
| `pub:<node>/<topic>#topic`, `#qos_depth`, `#qos_reliability` | resolved topic name and QoS the analysis read | `extracted` |
| `sub:<node>/<topic>#topic`, `#qos_depth`, `#qos_reliability` | the same for subscriptions | `extracted` |
| `sub:<node>/<topic>#take_mode`, `#take_timeout_ms` | `skip` or `block`, and the wait bound in milliseconds | policy keys, `explicitly_configured` |
| `link:<src>-><dst>/<topic>#after_delay` | nanoseconds | see [Link delays](#link-delays) |
| `param:<node>/<name>#value` | the parameter value | the declared default (`extracted`), or the launch file or a `--params-file` (`explicitly_configured`) |
| `link:<src>-><dst>/<action>#after_delay.async` | nanoseconds, 1 ms | every action channel except the goal request and response |
| `link:<src>-><dst>/<name>[<kind>]#after_delay.network` | nanoseconds | the `after` of the network connection of a link between two federates |
| `node:<node>#mechanism.message_filters` | the admitted synchronizers | `extracted`, or `unresolved` with RCLLF-H003 |
| `node:<node>#sync.message_filters`, `#sync.bna` | the parameters of an ExactTime or ApproximateTime synchronizer, or of a BoundedNearestToAnchor synchronizer | `extracted` |
| `sub:<node>/<topic>#stamp_provenance` | the stamp provenance of a BoundedNearestToAnchor input | `execution.yaml`; `unresolved` when missing |
| `node:<node>#mechanism.take` | a `take()` call | `unresolved` with RCLLF-R002 |
| `node:<node>#mechanism.tf2`, `#tf2.*`, `topic:/tf#provenance` | the tf2 records | see [tf2 records](#tf2-records) |

### Link delays

A `link:` record holds the `after` delay of one link between two nodes. The value comes
from the first of these that is set:

1. a `connections:` entry of `execution.yaml` for this link;
2. a per-link `after_delay_ns` in `system.json`;
3. the `--after-delay` flag of `colcon lf-generate`;
4. `defaults.after_delay` in `execution.yaml`;
5. 0, the default.

A topic link runs with this delay. A service link carries it in both directions. An
action link carries it on the goal request and response, and 1 ms on its other channels.
A federation replaces the delay of a link between two federates.

## Provenance

| Value | Meaning |
|---|---|
| `extracted` | Read from `system.json` (a literal in the C++ source, or the resolver's own re-derivation). |
| `explicitly_configured` | Set by a launch parameter file, an inline `parameters=` dict, a generate-time `--params-file`, an `execution.yaml` override, or an exec-config policy key. A subscription policy row (`sub:<fqn>/<topic>#<policy key>`) is always `explicitly_configured`, also when its value is a registry default; its evidence string tells the two apart: `registry-default:<key>` or `execution.yaml:<scope>`. |
| `measured_profiled` | A link delay from a `connections:` entry of `execution.yaml` with `reason: measured`, a value taken from a trace run. Only link delays carry it, and it never satisfies a gated record. |
| `unresolved` | No source supplied a value. Carries a `reason` (a hazard or refusal code) when one applies. |

## When generation stops { #the-fail-closed-gate }

The gate raises [RCLLF-R001, RCLLF-R002 and RCLLF-R003](../reference/diagnostic-codes.md#rcllf-r001).
It reads the records of `resolved_model.json`, not the diagnostics in `system.json`,
because an `execution.yaml` override or a generate-time `--params-file` can supply a
value after the analysis.

- **RCLLF-R001** (timer period unresolved): refuses unless a
  `nodes.<node>.timers.<timer>.period` override in `execution.yaml` supplies the value
  ([The timer-period override](#the-timer-period-override)). The binding matches each
  timer handle by its exact period in nanoseconds, so a timer needs a known period to be
  bound. Listing the code in `acknowledged_hazards` therefore leaves the refusal in
  place, and the generator writes no placeholder period.
- **RCLLF-R002** (a node depends on `tf2` or `take()`): refuses unless the code is
  listed in `acknowledged_hazards`; no `execution.yaml` value lifts it. A node with
  `message_filters` gets its own hazard code,
  [RCLLF-H003](../reference/diagnostic-codes.md#rcllf-h003), instead. For tf2 the refusal carries a
  subcode that names the conversion ([tf2 lookups](../guides/synchronizers-and-tf2.md)):
    - `tf2_direct_lookup` and `tf2_blocking_lookup`: use `rcllf_tf2::AcquisitionLookup`;
    - `tf2_listener_unadmitted`: use one `TransformListener(*buffer, this)` member;
    - `tf2_clock_mismatch`: use a Buffer on the node clock, with `/tf` from a node of the
      system;
    - `tf2_stamp_mismatch` and `tf2_stamp_unknown`: request a stamp on the node clock,
      `now()` or the `header.stamp` of an in-system or stamp-anchored input.

    `take()` has no conversion. Acknowledging RCLLF-R002 lets generation go on without
    making tf2 deterministic: the refused lookup answers with whatever the Buffer holds
    when the reaction runs.
- **RCLLF-R003** (`check` subcommand and the run gate): refuses when `resolved_model.json`
  is missing or an `inputs[*].sha256` no longer matches the file on disk.

## The timer-period override

A `nodes.<node>.timers.<callback>.period` entry in `execution.yaml`
([Timer start offsets and periods](../reference/execution-yaml.md#timer-start-offsets-and-periods))
gives a timer its period. The generated program declares the timer as
`timer t_<callback>(<offset>, <period>)`, and the entry changes the records as follows:

- The timer's `#period` record is `explicitly_configured` instead of `unresolved`, and
  the timer needs no acknowledgement.
- Every timer has a `#offset` record in milliseconds. Without an entry it is `extracted`
  with the analyzed `offset_ms`, which is the period: rclcpp fires a timer first one
  period after its creation.
- An entry that sets `offset` gives an `explicitly_configured` offset with evidence
  `execution.yaml:nodes.<node>.timers.<callback>.offset`.
- An entry that sets only `period` gives the offset that period, `explicitly_configured`
  with evidence `execution.yaml:nodes.<node>.timers.<callback>.period`.
- An entry for a timer the node does not have is a validation error that names the node
  and the timer and lists the node's timers.

## tf2 records { #tf2-records }

rcllf supports tf2 in one form ([tf2 lookups](../guides/synchronizers-and-tf2.md)): a
`tf2_ros::TransformListener(*buffer, this)` member whose `/tf` and `/tf_static` the
binding feeds into the Buffer inside LF reactions, and lookups through
`rcllf_tf2::AcquisitionLookup`. A node in this form gets these records:

| Record | Value | Provenance |
|---|---|---|
| `node:<fqn>#mechanism.tf2` | the listener members, the broadcaster members with their topic, and the clock of the Buffer | `extracted`; for every other form `unresolved` with RCLLF-R002, the value lists the subcodes |
| `node:<fqn>#tf2.lookup.<member>` | `wait_bound_ns`, `on_timeout`, `buffer`, `buffer_clock`, `tf2_ros_version` of one `AcquisitionLookup` member | `extracted` from the constructor literals; `explicitly_configured` when `execution.yaml` sets them |
| `node:<fqn>#tf2.sample_stamp.<member>` | for every `request` call of the member: the stamp expression and its source | `extracted`, `explicitly_configured` for a stamp-anchored topic, or `unresolved` |
| `topic:/tf#provenance`, `topic:/tf_static#provenance` | where the stamps of the transforms on the listener's topic come from | `extracted` for an in-system publisher, `explicitly_configured` for an `external_topics` entry with `anchor: stamp`, `unresolved` with RCLLF-R002 otherwise |

A node that only broadcasts transforms is supported without a record of its own.

**Wait bound and `on_timeout`.** The analyzer reads them from the `AcquisitionLookup`
constructor. `execution.yaml` can set both per node under `nodes.<node>.tf2`, and then
`execution.yaml` wins. The `tf2.lookup` record becomes `explicitly_configured`, keeps
the constructor values under `literal`, and lists the keys it took from `execution.yaml`
under `configured`.

**The stamp of a request.** The Buffer runs on the node clock, which is LF logical time
under rcllf, so the stamp of a request must be a time on that clock. The analyzer
follows the stamp argument of every `<member>->request(...)` call, through
`rclcpp::Time(...)`, added or subtracted durations, and locals or members set from one
source. It admits two sources:

- `node_clock`: the node's own `now()` or `get_clock()->now()` (`extracted`);
- a message: `<msg>->header.stamp` of a message the node receives in a subscription
  callback. Its topic is published by a node of the system (`source: in_system` with its
  publishers, `extracted`), or `execution.yaml` declares it under `external_topics` with
  `anchor: stamp` (`source: external_stamp`, `explicitly_configured`).

Every other stamp leaves the record `unresolved` with RCLLF-R002, under one of two
subcodes:

- `tf2_stamp_mismatch`: any other clock (`RCL_SYSTEM_TIME`, `RCL_STEADY_TIME`,
  `std::chrono` clocks, a separate `rclcpp::Clock`), or a message from outside the
  system without a stamp anchor;
- `tf2_stamp_unknown`: a stamp the analyzer cannot follow (a constant, a variable set
  from two sources, a message variable that no subscription callback receives), or an
  adapter with no `request` call the analyzer sees.

The analyzer takes the `header.stamp` of an in-system publisher as that node writes it,
without checking how the node computes it.

## CLI

```bash
python3 -m colcon_lf.resolved_model resolve system.json \
  [--params-file p1.yaml [--params-file p2.yaml ...]] [--exec-config execution.yaml] \
  [-o resolved_model.json] [--workspace path/to/packages]

python3 -m colcon_lf.resolved_model check resolved_model.json [--workspace path/to/packages]
```

`colcon lf-generate` accepts the same `--params-file` and `--exec-config` flags.
`--params-file` is repeatable, later files win, and it stands for
`--ros-args --params-file` appended at run time.

## Limitations

- The analyzer resolves literal timer periods. A period computed from a parameter (for
  example `1 / rate_hz`) leaves `period_ms` null and the `#period` record `unresolved`
  until a period override supplies it.
- rcllf detects `take()` and refuses it. A node with an explicit `take()`,
  `take_serialized()` or `take_loaned()` call gets an `unresolved`
  `node:<fqn>#mechanism.take` record with reason RCLLF-R002, and
  `colcon lf-generate` exits 1 for it.
- rcllf supports tf2 in one form ([tf2 lookups](../guides/synchronizers-and-tf2.md#tf2-lookups)), whose records
  [tf2 records](#tf2-records) lists, and refuses every other use with an RCLLF-R002
  subcode. For example,
  `colcon lf-generate --package tf_listener_example` refuses `tf_listener` with
  `tf2_direct_lookup`, because it calls `lookupTransform` on the Buffer.
