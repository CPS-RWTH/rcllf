# Semantic Trace Schema

The `rcllf` LTTng provider (schema `rcllf.events/1`) records the events of the
generated program: the identity of every tracked publication, followed through
expectation, sample and LF dispatch. The provider lives in `libros2_lf_binding.so`. A
stock ROS 2 run records no `rcllf` events. `lf-eval` reads the events and gives each of
its claims three [status codes](#status-codes).

The source of truth is
`packages/lf-frame/ros2_lf_binding/include/ros2_lf_binding/rcllf_trace_schema.h`.
`tools/lf_eval/lf_eval/semantic/schema.py` mirrors it, and
`tools/lf_eval/tests/semantic/test_schema_parity.py` fails when the two drift.

## Read the events of a run { #produce-one }

Trace the generated program (see
[Record a trace](../features/tracing.md#recording-a-trace)), then print the `rcllf`
events of the run with `babeltrace2`:

```bash
babeltrace2 output/experiments/trace_<timestamp>/ust | grep rcllf:dispatch_end
```

One line of a run of the generated `pubsub_example` program:

```text
[10:40:44.418221772] (+0.000004220) enzo rcllf:dispatch_end: { cpu_id = 21 }, { vpid = 2030779, vtid = 2030813, procname = "Bringup" }, { epoch = 15818350373098743036, cat = 4, seq = 2, dispatch_id = 1, outcome = 255, retained_id = 0, join_wait_ns = 0, callback_ran = 1, cutoff = -1, missing_hook = 0 }
```

The first brace holds the CPU, the second the contexts that `docker/trace.sh` adds. The
third holds the event fields: the three [common fields](#common-fields) (`epoch`,
`cat`, `seq`) and the fields of [`dispatch_end`](#events).

## Common fields

Every event starts with `epoch` (u64, the run epoch), `cat` (u8, the category) and
`seq` (u64). `seq` counts per epoch and category, from 1. An event takes a `seq` only
when it is enabled in the session and the trace is not closed yet. The `run_end` group
(`run_end_publisher`, `run_end_edge`, `run_end`) is emitted after the trace closes,
with `seq` 0. `run_end.totals[c]` is the number of category `c` events that took a
`seq`, and `run_end.attempts[c]` the number that the producers offered.

## Categories

| Code | Category | Producer |
|---|---|---|
| 0 | `lifecycle` | runtime lifecycle |
| 1 | `publication` | publication gate |
| 2 | `delivery` | correspondence table and runtime |
| 3 | `sample` | ingress |
| 4 | `dispatch` | reaction dispatch and correspondence runtime |
| 5 | `cleanup` | correspondence runtime |
| 6 | `policy` | reserved |
| 7 | `tuple` | reserved (message_filters) |

## Events

Field kinds: `int` (CTF integer), `text` (CTF string), `gid` (16 bytes), `totals` (one
u64 per category). "Since" is the schema minor version that added the event; a field
added later names its version in brackets. A reader treats a field that an older trace
lacks as absent.

| Event | Category | Since | Fields beyond the common three |
|---|---|---|---|
| [`run_begin`](#run_begin) | `lifecycle` | 1.0 | `schema_major`, `schema_minor`, `binding_version` (text), `static_manifest_hash` (text), `generated_source_hash` (text), `model_hash` (text), `build_id` (text), `executable` (text), `pid`, `boot_id` (text), `host` (text), `clock_monotonic_ns`, `clock_realtime_ns`, `clock_lf_physical_ns`, `clock_read_gap_ns`, `res_monotonic_ns`, `res_realtime_ns`, `lf_start_time_ns`, `lf_clock_sync`, `ancestry` (text, 1.3), `run_token` (text, 1.4) |
| `provider` | `lifecycle` | 1.0 | `category`, `provider_version`, `compiled_in` |
| `backlog` | `lifecycle` | 1.0 | `gid` (gid), `first_ordinal`, `last_ordinal`, `refused` |
| [`lf_start`](#run_begin) | `lifecycle` | 1.1 | `lf_start_time_ns`, `lf_start_microstep` |
| `publication` | `publication` | 1.0 | `gid` (gid), `ordinal`, `result`, `api`, `origin`, `rid`, `dispatch_id`, `tag_time`, `tag_microstep` |
| [`actuation_late`](#actuation_late) | `publication` | 1.6 | `rid`, `topic` (text), `tag_time`, `tag_microstep`, `physical_ns`, `lateness_ns`, `bound_ns` |
| `expectation` | `delivery` | 1.0 | `gid` (gid), `ordinal`, `edge`, `instance`, `generation` |
| `carrier` | `delivery` | 1.0 | `edge`, `op`, `count`, `release_tag_time` |
| `terminal` | `delivery` | 1.0 | `gid` (gid), `ordinal`, `edge`, `outcome` |
| `sample` | `sample` | 1.0 | `edge`, `gid` (gid), `ordinal`, `outcome`, `retained_id`, `arrival_physical_ns` |
| [`external_arrival`](#external_arrival) | `sample` | 1.1 | `rid`, `gid` (gid), `ordinal`, `record_id`, `arrival_physical_ns`, `stamp_ns` (1.5), `tag_ns` (1.5), `insert_ns` (1.5), `disposition` (1.5) |
| [`tf2_request`](#tf2_request-and-tf2_outcome) | `sample` | 1.7 | `node` (text), `id`, `target` (text), `source` (text), `stamp_ns`, `tag_time`, `tag_microstep`, `wait_bound_ns`, `on_timeout` (text), `adapter` (1.8), `oldest_common_ns` (1.8), `latest_common_ns` (1.8) |
| [`tf2_outcome`](#tf2_request-and-tf2_outcome) | `sample` | 1.7 | `node` (text), `id`, `outcome` (text), `stamp_ns`, `tag_time`, `tag_microstep`, `wait_logical_ns`, `wait_physical_ns`, `latest_common_ns`, `adapter` (1.8), `oldest_common_ns` (1.8) |
| `dispatch_begin` | `dispatch` | 1.0 | `dispatch_id`, `rid`, `entry_kind`, `edge`, `gid` (gid), `ordinal`, `tag_time`, `tag_microstep` |
| [`dispatch_end`](#dispatch_end) | `dispatch` | 1.0 | `dispatch_id`, `outcome`, `retained_id`, `join_wait_ns`, `callback_ran`, `cutoff` (1.2), `missing_hook` (1.2) |
| [`ingress_callback_start`](#ingress_callback_start) | `dispatch` | 1.2 | `entry` (text), `rid`, `node` (text), `callback` (text), `lf_thread_id`, `gettid`, `tag_time`, `tag_microstep`, `ingress_record_id` |
| `cleanup` | `cleanup` | 1.0 | `released_retained`, `carrier_records_closed`, `reason` |
| `run_end_publisher` | `lifecycle` | 1.0 | `gid` (gid), `tracked`, `accepted`, `failed`, `refused_no_context`, `refused_undeclared_effect`, `refused_edge_not_admitted`, `nested`, `unsupported_api`, `first_traced_ordinal`, `untracked` |
| `run_end_edge` | `lifecycle` | 1.0 | `edge`, `expectations`, `matched`, `terminal_other`, `samples_taken`, `samples_retained`, `orphan_dispatches`, `count_mismatch` |
| `run_end` | `lifecycle` | 1.0 | `totals` (totals), `attempts` (totals), `n_publishers`, `n_edges`, `untracked_publishes`, `identity_faults`, `reconciled`, `clock_monotonic_ns`, `clock_realtime_ns`, `clock_lf_physical_ns`, `clock_read_gap_ns` |

Fields without a kind are `int`.

### `run_begin` and `lf_start` { #run_begin }

`run_begin` is emitted before reactor-c picks its start time, so its
`lf_start_time_ns` is 0. `lf_start` is emitted once per epoch at the first startup
dispatch and carries reactor-c's start tag. In a federation that is the start tag
negotiated with the RTI, the same in every federate. Tags are measured from it. A
schema 1.0 trace has no `lf_start`; a reader then takes the earliest observed tag and
says so.

- `ancestry` (1.3) is the process's chain of parent PIDs, read from `/proc` when
  `run_begin` is emitted: space separated, parent first, up to PID 1. LTTng user-space
  tracing has no parent PID context, so this field links a publishing process to the
  launcher of its run, also through a shell or wrapper that is not traced and has
  exited.
- `run_token` (1.4) is the value of
  [`RCLLF_RUN_TOKEN`](environment-variables.md#rcllf_run_token), read once per process,
  or the empty string. `ros2 launch` passes the variable on to every node process. A
  fresh token per launch tells the processes of one run apart from another program in
  the same trace session, where a PID can be reused. The ancestry then only
  cross-checks a process without a token.

### `dispatch_end`

`cutoff` (1.2) is the absolute cutoff tag in ns of the expectation that the dispatch
joined: its publish tag plus the edge's delay `d` plus its timeout `T` (see
[Missing Messages](../features/missing-messages.md)). It is -1 when the expectation has
no cutoff:

- on a `local_now` edge, where writer and reader are in one process and the outcome is
  decided when the publish returns, so a missing message is `LOST` at once;
- on an edge without a timeout;
- for every dispatch that is not a correspondence drain.

A local edge that rebinds its subscription or is deferred is not `local_now`, and it
carries a cutoff when it has a timeout. The trace manifest marks a `local_now` edge with
`"local_now": true, "cutoff": "none"`. Subtract `lf_start_time_ns` of `lf_start` from a
cutoff of 0 or more to get the elapsed value of the JSON record; -1 stays -1
(`lf_eval.semantic.schema.cutoff_elapsed` returns `None` for it).

`missing_hook` (1.2) says which callback delivered a missing message: `NA` when the
dispatch delivered no missing message, `NONE` when the subscription registered neither
a deadline nor a message lost callback, `SHUTDOWN` when shutdown had begun, and
otherwise the first callback that ran, `DEADLINE` before `MESSAGE_LOST`. Both fields are
the LTTng copies of `cutoff_elapsed` and `missing_hook` in the
[JSON dispatch record](#correspondence-json-records).

### `external_arrival`

<a id="fields-added-in-11-external-arrivals"></a>
A subscription on an [external topic](../features/external-topics.md) has no publisher
inside the system. The ingress thread takes each of its messages and emits one
`external_arrival`. `record_id` is a counter per process and also the payload of the LF
physical action that the binding schedules at that moment, so `arrival_physical_ns` is
the wall-clock time that the message's tag derives from. `gid` and `ordinal` are the
sender's publisher GID and publication sequence number as DDS reports them.

The callback run that consumes the message emits `dispatch_begin` with `entry_kind`
`EXTERNAL_SUB` (1.1) and with `rid`, `gid` and `ordinal` copied from the arrival, and a
`dispatch_end` whose `retained_id` is the same `record_id`. Join on `record_id` to pair
every arrival with its callback run. The binding schedules the action first and emits
`external_arrival` right after, so the event's trace timestamp can come after the
`dispatch_begin` it caused. Order arrivals by `arrival_physical_ns`. An arrival without
a dispatch was refused by LF because the program was stopping, or was still queued at
the end of the run.

A lifecycle node can destroy its external subscription after the ingress thread took a
message and before the callback ran. Stock ROS 2 destroys that message with the
subscription, so the binding runs no callback for it either. Its `dispatch_end` has
`callback_ran` 0 and `outcome` `LOST`. With `RCLLF_TRACE_CALLBACKS=1` the JSON log
also carries an `external_lifecycle_drop` record with the `rid` and `record_id`.

<a id="fields-added-in-15-stamp-anchored-arrivals"></a>
A topic declared with `anchor: stamp` (see
[Anchoring a topic at `header.stamp`](../features/external-topics.md#anchoring-a-topic-at-headerstamp))
is inserted at a tag derived from the message's `header.stamp`. Each of its messages
emits one `external_arrival` whose `disposition` (1.5) says what became of it:

- `stamp_ns` is `header.stamp` in ns.
- `tag_ns` is the tag the message was inserted at, in ns after the start tag. For
  `OVERRUN`, `COLLISION` and `AFTER_STOP` it is the tag it would have had. A `LATE`
  message is decided before a tag is computed and carries -1.
- `insert_ns` is the wall-clock time right after the insert for `ADMITTED`, and 0
  otherwise.

A topic anchored at its arrival emits `ARRIVAL` with `stamp_ns` 0, `tag_ns` -1 and
`insert_ns` 0. A collision reports both messages of the tag: the one already queued
gets a second `external_arrival` with `COLLISION` when its event is removed, with its
own `arrival_physical_ns` and `stamp_ns`. A stamp-anchored `/tf` or `/tf_static`
message whose transforms do not all carry one `header.stamp` is not admitted and gets
`TF_MIXED_STAMPS` (1.7). A trace older than 1.5 has none of these fields; a reader
treats every arrival as `ARRIVAL`.

### `ingress_callback_start`

The ingress drain emits this event each time it hands an infrastructure service
request, such as `get_parameters` or `change_state`, to its rclcpp service. Its fields
are those of the `callback_start` JSON line that `RCLLF_TRACE_CALLBACKS=1` prints for
the same call; the event needs no environment variable. `node` is the ingress key,
`callback` the service suffix and `ingress_record_id` the ingress record of the
request (the `record` of the `ingress` JSON lines). `rid` is -1, because the drain is
not a reaction of the user node.

### `actuation_late`

A topic with `publishers.<node>.<topic>.output_deadline_ns` in `execution.yaml` (see
[output deadline](../features/execution-config.md#publishers-output-deadline)) is
checked in the publication gate right before the real publish. A publish whose
`lateness_ns = physical_ns - tag_time` exceeds `bound_ns` emits one `actuation_late`
and is published anyway. `rid` is the publishing reaction, `topic` the resolved topic,
`tag_time` and `tag_microstep` the reaction's absolute tag, and `physical_ns` the
`lf_time_physical()` reading of the check.

### `tf2_request` and `tf2_outcome`

These are the LTTng copies of the `RCLLF_TF2` `tf_request` and `tf_outcome` JSON lines
that an [`rcllf_tf2::AcquisitionLookup`](../features/tf2.md) writes.
The transform itself is only in the JSON line.

- `node` is the lookup's node name, `adapter` (1.8) the lookup's construction ordinal
  on its node (0 for the first `AcquisitionLookup` the node makes), and `id` the
  request id, which counts per adapter. `(node, adapter, id)` pairs a request with its
  single outcome. In a 1.7 trace, two lookups of one node can share a `(node, id)`.
- `stamp_ns` is the requested stamp. `tag_time` and `tag_microstep` are the absolute tag
  of the request or of the decision.
- `on_timeout` and `outcome` use the `execution.yaml` spelling: `reject`, `failure`,
  `fallback:<name>`, and `ok` for an outcome.
- `wait_logical_ns` is the decision tag minus the request tag. `wait_physical_ns` is the
  steady-clock time between them; it is recorded, and rcllf makes no promise about it.
- `oldest_common_ns` (1.8) and `latest_common_ns` are the Buffer's available interval
  for the frame pair when the request is made or decided. `latest_common_ns` is tf2's
  latest common time. `oldest_common_ns` is the latest of the oldest stamps of the
  links along the path between the two frames, static links left out.

The interval values:

| Value | Meaning |
|---|---|
| a time in ns | The available interval. When `oldest_common_ns > latest_common_ns`, the links hold stamps that do not overlap, so no stamp can be transformed. |
| 0 and 0 | Every link on the path is static; tf2 answers for any stamp. |
| -1 | tf2 cannot connect the two frames. |
| -2 (JSON `"unavailable"`) | The path's interval is not one exact range: a child frame had another parent within the samples the Buffer holds for it, or a dynamic link holds only samples stamped 0. |

A dynamic link whose oldest stamp is 0 ns reports 1 ns, because tf2 reads time 0 as
"the latest transform". The lookup finds each link's range by bisection over tf2's
public API (`canTransform` and `_getParent`), exact to the nanosecond. tf2 does not list
a link's samples, so a change of parent that starts and ends between two probes is not
seen.

## Codes

- `rcllf_trace_outcome`: `PENDING` = 0, `MATCHED` = 1, `NOT_READY` = 2, `TIMED_OUT` = 3, `LOST` = 4, `REJECTED` = 5, `UNBOUND` = 6, `UNSUPPORTED` = 7, `DUPLICATE` = 8, `OVERFLOW` = 9, `EPOCH_CLOSE` = 10, `PUSH_OVERFLOW` = 11, `SCHEDULE_REFUSED` = 12, `READER_REPLACED` = 13, `NONE` = 255
- `rcllf_trace_sample_outcome`: `RETAINED` = 0, `UNSUPPORTED` = 1, `UNRESOLVED` = 2, `LATE` = 3, `DUPLICATE` = 4, `REJECTED_IDENTITY` = 5, `OVERFLOW` = 6, `EPOCH_CLOSE` = 7, `STALE_READER` = 8, `POOLED` = 9
- `rcllf_trace_origin`: `ADMITTED` = 0, `NO_CONTEXT` = 1, `UNDECLARED_EFFECT` = 2, `EDGE_NOT_ADMITTED` = 3, `UNSUPPORTED_API` = 4, `NESTED` = 5
- `rcllf_trace_pub_result`: `ACCEPTED` = 0, `FAILED` = 1
- `rcllf_trace_api`: `PUBLISH` = 0, `SERIALIZED` = 1, `LOANED` = 2
- `rcllf_trace_entry_kind`: `TIMER` = 0, `LEGACY_SUB` = 1, `CORR_SUB` = 2, `SERVICE` = 3, `ACTION` = 4, `EXTERNAL_SUB` = 5
- `rcllf_trace_carrier_op`: `EMIT` = 0, `ARRIVE` = 1, `DRAIN` = 2, `REFUSED` = 3
- `rcllf_trace_cleanup_reason`: `SHUTDOWN` = 0, `EPOCH_CLOSE` = 1
- `rcllf_trace_missing_hook`: `NA` = 0, `NONE` = 1, `SHUTDOWN` = 2, `DEADLINE` = 3, `MESSAGE_LOST` = 4
- `rcllf_trace_ext_disposition` (schema 1.5): `ARRIVAL` = 0, `ADMITTED` = 1, `LATE` = 2, `OVERRUN` = 3, `COLLISION` = 4, `AFTER_STOP` = 5, `REFUSED` = 6, `TF_MIXED_STAMPS` = 7 (schema 1.7)

Outcome, sample outcome and origin codes are the ordinals of the correspondence enums in
`src/correspondence.hpp`; the outcomes are defined under
[Publication Correspondence](../features/correspondence.md#outcomes). `NONE` (255)
marks the `dispatch_end` of a timer or legacy entry, which has no expectation. New codes
are appended; existing codes keep their numbers.

## Walking a chain

Keys connect the events of one chain, with no timestamp comparison.
`dispatch_begin(dispatch_id)` produces `publication(gid, ordinal, dispatch_id)`, which
creates one `expectation` per admitted edge. Ingress takes the message and emits
`sample(edge, gid, ordinal, retained_id)`. The subscriber's dispatch emits
`dispatch_begin(edge, gid, ordinal)` and `dispatch_end(retained_id)` when it consumes
it. Every expectation ends in exactly one `terminal`.

## Status codes { #status-codes }

`lf-eval` gives every correspondence, chain and hop latency claim three statuses (see
[identity metrics](lf-eval-metrics.md#identity-metrics)):

| Status | Values | Fails when |
|---|---|---|
| Integrity, per epoch and channel | `complete`, `incomplete` | The event stream of the run has a gap. |
| Coverage, per claim | `covered`, `uncovered`, `unsupported` | The provider did not record what the claim needs. |
| Reconciliation, per admitted edge | `reconciled`, `unreconciled`, `not_evaluated` | The events of an edge do not add up. `not_evaluated` when either of the first two fails. |

A claim is `supported` only when all three pass. Every epoch of a run feeds every claim
of that run. A drop on the `ros2` channel fails only the claims that read `ros2`, and a
drop on `rcllf` only those that read `rcllf`. Each failure names its reason in
brackets, for example `incomplete(no_run_manifest)`.

`lf-eval` reads the `rcllf` events from a `tracing/` folder in the run directory. A run
recorded with `docker/trace.sh` (the `tracer` service) has `ust/` instead, so its
analysis ends with one claim of kind `analysis` that is
`incomplete(analyzer_error:FileNotFoundError)`. A run without a run manifest is
`incomplete(no_run_manifest)`. A stock run has no provider, so its claims are
`unsupported(provider_absent)`.

**Integrity reasons:** `no_run_manifest`, `discarded:<channel>`,
`discards_unknown:<channel>`, `crosscheck_discard`, `missing_producer:<executable>`,
`no_begin`, `no_end`, `seq_gap:<category>:<first missing seq>`, `seq_duplicate`,
`schema_version`, `manifest_mismatch`, `read_error`, `missing_close:publisher` and
`missing_close:edge` (a count of close records that differs from `run_end`),
`duplicate_publisher_gid` (two tracked publishers share a GID), and
`analyzer_error:<exception>` (the analysis of the run raised, so the run has one claim
of kind `analysis`).

**Coverage reasons:** `unsupported` with `provider_absent`, `legacy:<reason>`,
`clock_domain` and `multi_epoch` (edges are reconciled inside one process);
`uncovered` with `provider_disabled:<event>`, `provider_filtered:<event>`,
`provider_silent:<category>`, `uninstrumented_api`, `path_bypass` and
`ros2_provider_missing`.

**Reconciliation reasons:** `missing_terminal`, `duplicate_terminal`,
`terminal_without_expectation`, `orphan_dispatch`, `dispatch_without_end`,
`sample_key_mismatch`, `missing_publication`, `missing_expectation`,
`summary_mismatch`, `in_process`, and `producer_orphan_dispatch` and
`producer_count_mismatch` (the runtime's own fault counters per edge in
`run_end_edge`).

## Correspondence JSON records

Besides the LTTng provider, the correspondence runtime prints one JSON line per event
when [`RCLLF_TRACE_CALLBACKS`](environment-variables.md#rcllf_trace_callbacks) is set,
each with `"event":"corr"` and a `kind`. The fields for
[missing messages](../features/missing-messages.md):

| `kind` | Field | Meaning |
|---|---|---|
| `dispatch` | `missing_hook` | For a missing outcome, the first event callback that ran: `deadline`, `message_lost`, `none` (neither registered) or `shutdown` (shutdown had begun). `n/a` for every other outcome. |
| `dispatch` | `missing_hooks` | Every event callback that ran, in call order, for example `["deadline","message_lost"]`. Empty when none ran. |
| `dispatch` | `cutoff_elapsed` | The cutoff of the expectation, elapsed ns, or -1 when it has none (a `local_now` edge, an edge without a timeout). |
| `missing_hook` | `edge`, `gid`, `ordinal` | The missing message. |
| `missing_hook` | `total` | The logical count passed to every callback as `total_count`. |
| `missing_hook` | `hooks` | The same list as `missing_hooks`. One record per missing message whose callbacks ran. |
| `silence_deadline` | `edge` | The drain edge of the subscription whose [deadline window](../features/missing-messages.md#a-producer-that-falls-silent) ended with no message. |
| `silence_deadline` | `window_start_elapsed`, `window_end_elapsed` | The window, elapsed ns; the record's tag is its end. |
| `silence_deadline` | `period_ns`, `total` | The QoS deadline D, and the `total_count` passed to `deadline_callback`. |
| `silence_deadline` | `hook` | `deadline` (the callback ran), `inactive` (the node was not active) or `shutdown` (shutdown had begun). |

## Changes by version

| Schema | Adds |
|---|---|
| 1.0 | the lifecycle, publication, delivery, sample, dispatch and cleanup events |
| 1.1 | [`lf_start`](#run_begin), [`external_arrival`](#external_arrival) and the entry kind `EXTERNAL_SUB` |
| 1.2 | [`cutoff` and `missing_hook`](#dispatch_end) on `dispatch_end`, [`ingress_callback_start`](#ingress_callback_start) |
| 1.3 | [`ancestry`](#run_begin) on `run_begin` |
| 1.4 | [`run_token`](#run_begin) on `run_begin` |
| 1.5 | [stamp-anchored arrival fields](#external_arrival) on `external_arrival` |
| 1.6 | [`actuation_late`](#actuation_late) |
| 1.7 | [`tf2_request`, `tf2_outcome`](#tf2_request-and-tf2_outcome), the disposition `TF_MIXED_STAMPS` |
| 1.8 | [`adapter` and the available interval](#tf2_request-and-tf2_outcome) on the tf2 events |

??? note "Test hooks for contributors"

    Three variables exist for the output checks:

    | Variable | Effect |
    |---|---|
    | `RCLLF_TEST_TRACE_DROP_SEQ=<category>:<n>` | takes seq `n` without emitting it |
    | `RCLLF_TEST_TRACE_SKIP_RUN_END=1` | suppresses `run_end` |
    | `RCLLF_TEST_TRACE_BURST=<n>` | emits `n` extra `provider` events after `run_begin` to overflow a small buffer |

    The traced output checks (`tools/colcon_lf/tests/runtime/test_runtime_semantic_trace.py`)
    run only with `RCLLF_RUN_SEMANTIC_TRACE=1`, since they start their own
    `lttng-sessiond`.

## Next steps

- [lf-eval Metrics](lf-eval-metrics.md): the metrics computed from these events.
- [Publication Correspondence](../features/correspondence.md): what the outcomes mean
  for a running program.
