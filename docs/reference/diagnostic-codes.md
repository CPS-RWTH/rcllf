# Diagnostic codes

Every `RCLLF-` diagnostic code has a severity, a stage that raises it, a meaning, a fix
and a rule on whether it can be acknowledged. An H code marks a
[hazard](../guides/change-your-code.md#hazards): a construct in the node code that the
generated program cannot run with rcllf's guarantees. The analyzer finds the H codes,
and the program checks some of them again when it starts. An R code comes from
generation or from the running program. Listing a code under
[`acknowledged_hazards`](execution-yaml.md#acknowledged_hazards) in `execution.yaml`
lets generation go on for the codes whose entry allows it. The
[support matrix](../guarantees/support-matrix.md) names the feature behind each code.

| Code | Title | Severity | Raised at | Can be acknowledged |
|---|---|---|---|---|
| [RCLLF-H000](#rcllf-h000) | Unknown QoS reliability | info | analyze; start-up | No |
| [RCLLF-H001](#rcllf-h001) | Best-effort input subscription | warning | analyze; start-up | No |
| [RCLLF-H002](#rcllf-h002) | Depth-1 subscription queue | warning | analyze; start-up | No |
| [RCLLF-H003](#rcllf-h003) | message_filters outside the admitted two-input form | error | generate gate | Yes |
| [RCLLF-H004](#rcllf-h004) | Dynamically computed topic name | warning | analyze | No |
| [RCLLF-H005](#rcllf-h005) | Lifecycle hook override skips the base call | warning | analyze | No |
| [RCLLF-H006](#rcllf-h006) | Timer created outside the constructor or a lifecycle hook | warning | analyze | No |
| [RCLLF-H007](#rcllf-h007) | Callback in a form the analyzer cannot model | error | generate gate | Yes |
| [RCLLF-H008](#rcllf-h008) | Sleep on the node's ROS clock | warning | analyze; run | No |
| [RCLLF-H009](#rcllf-h009) | Blocking service client | error | generate gate | Yes |
| [RCLLF-H010](#rcllf-h010) | BoundedNearestToAnchor synchronizer admitted | info | analyze | No |
| [RCLLF-H011](#rcllf-h011) | Action server sending from its own thread | error | generate gate; run | Yes |
| [RCLLF-H012](#rcllf-h012) | Request sent from a service handler or response callback | error | generate gate; run | Yes |
| [RCLLF-H013](#rcllf-h013) | Endpoint created outside the constructor | error | generate gate | Yes |
| [RCLLF-H014](#rcllf-h014) | Work in main() outside callbacks | error | generate gate | Yes |
| [RCLLF-H015](#rcllf-h015) | Endpoints in a template base class the analyzer cannot substitute | error | generate gate | Yes |
| [RCLLF-H016](#rcllf-h016) | Ambiguous compile variant | error | generate gate | Yes |
| [RCLLF-H017](#rcllf-h017) | Intra-process communication | error | analyze; generate gate; start-up | Yes |
| [RCLLF-H018](#rcllf-h018) | Constructor sample on a transient_local publisher deeper than one | error | analyze; generate gate | Yes |
| [RCLLF-R001](#rcllf-r001) | Timer period unresolved | error | generate gate | No |
| [RCLLF-R002](#rcllf-r002) | tf2 or take() mechanism unresolved | error | generate gate | Yes |
| [RCLLF-R003](#rcllf-r003) | Resolved model stale | error | start-up (run gate); `python3 -m colcon_lf.resolved_model check` | No |
| [RCLLF-R004](#rcllf-r004) | Second server of an in-system service | error | run | No |

The severities, stages and message kinds of the entries mean:

| Term | Meaning |
|---|---|
| **error** | Generation refuses unless the code is acknowledged, for the codes whose entry allows it. Acknowledging skips the check; the problem stays in the generated program |
| **warning**, **info** | Printed, never blocking |
| Raised at *analyze* | `colcon lf-analyze` finds it and stores it in `system.json` |
| Raised at *generate gate* | `colcon lf-generate` reads the findings and enforces severity |
| Raised at *start-up* or *run* | The binding, when the program runs |
| Message (*real*) | Printed by a run of a packaged example |
| Message (*template*) | The message text as the code builds it, with `<placeholders>` |

## RCLLF-H000 {#rcllf-h000}

**Unknown QoS reliability**

- Severity: info
- Raised at: analyze; start-up
- Can be acknowledged: No (info prints only).

**Meaning.** The analysis could not read the QoS reliability of a subscription or publisher (an expression it cannot resolve). The checks for H001 and H002 cannot run on it, so it is a blind spot in the analysis, not a measured risk. At start-up the binding checks H001 and H002 on the effective value and logs it, for example `rcllf corr: RCLLF-H000 subscription RID 5 (DetectorNode::image_callback) on '/sentry/image': the analysis saw no reliability, the subscription runs best effort`.

**What to do.** Write the QoS as a literal or a named profile so the analysis can read it, or check the effective reliability by hand.

Message (template):

```text
subscription '<topic>' on node '<node>': QoS reliability could not be determined during analysis (unrecognized QoS expression) - treat the effective reliability as unknown, not safe.
```

## RCLLF-H001 {#rcllf-h001}

**Best-effort input subscription**

- Severity: warning
- Raised at: analyze; start-up
- Can be acknowledged: No (warning prints only).

**Meaning.** A subscription uses `best_effort` reliability, so the transport may drop a message. A dropped message is not a late one: under logical time it can leave a reaction waiting with no error. The code becomes info when every edge into the subscription is admitted for correspondence, because a drop is then reported as a missing outcome.

**What to do.** Use `reliable` QoS, set `take_mode: block` for the subscription, or accept the risk knowingly. [Legacy edges](../guarantees/delivery.md#stale-or-no-message) describes what the receiving reaction then sees.

Message (template):

```text
subscription '<topic>' on node '<node>': best_effort QoS reliability - messages may be dropped in transit; LF's deterministic tag semantics do not compensate for transport drops.
```

## RCLLF-H002 {#rcllf-h002}

**Depth-1 subscription queue**

- Severity: warning
- Raised at: analyze; start-up
- Can be acknowledged: No (warning prints only).

**Meaning.** A subscription has queue depth 1 on a topic with a publisher in the same system. A burst of publishes between two reactions keeps only the newest message. For admitted edges the binding raises the reader to `reader_depth` (default 8); start-up logs, for example, `RCLLF-H002 admitted edge 5 PlannerNode -> ControllerNode on '/sentry/plan': ... rcllf keeps 8 sample(s) in the reader`.

**What to do.** Nothing, if you only want the latest value. Otherwise raise the depth in the node.

Message (template):

```text
subscription '<topic>' on node '<node>': queue depth 1 with an in-model publisher - a burst of publishes between reactions will drop all but the most recent message.
```

## RCLLF-H003 {#rcllf-h003}

**message_filters outside the admitted two-input form**

- Severity: error
- Raised at: generate gate
- Can be acknowledged: Yes.

**Meaning.** The node uses `message_filters` outside the two-input forms that rcllf supports ([message_filters](../guides/synchronizers-and-tf2.md)). The message lists the reasons, including `sync_input_legacy:<reason>` (an input on a legacy edge) and `sync_input_delay_mixed` (two links into one input carry different delays), or asks you to re-run `colcon lf-analyze` when the scan result is missing. The two inputs may carry different delays. Generation then warns with `sync_queue_skew` when the input with the smaller delay can deliver at least the queue size of messages before the other input's message of the same publish time arrives ([Inputs with different delays](../guides/synchronizers-and-tf2.md#inputs-with-different-delays)).

**What to do.** Rewrite the node to the two-input form, or list the code under `acknowledged_hazards`; the unsupported synchronizer is then not modelled.

Message (template):

```text
node '<node>' uses message_filters in a form rcllf does not support: <reasons>. Supported is a ... Generation refuses ...
```

## RCLLF-H004 {#rcllf-h004}

**Dynamically computed topic name**

- Severity: warning
- Raised at: analyze
- Can be acknowledged: No (warning prints only).

**Meaning.** A publisher, subscription or other endpoint builds its topic name at run time (concatenation, a member, a parameter or a computed expression), so the analysis cannot resolve it and the connection may be missing from the generated model.

**What to do.** Use a string literal or a `constexpr`/`const char[]` constant if the edge must appear.

Message (real):

```text
publisher (name unresolved) on node 'dynamic_publisher_node': the topic name is built at runtime (concatenation, member/parameter reference, or computed expression), so it could not be resolved statically - this connection may be missing from the extracted graph. Use a string literal or a `constexpr`/`const char[]` constant if this edge must appear in the generated model.
```

## RCLLF-H005 {#rcllf-h005}

**Lifecycle hook override skips the base call**

- Severity: warning
- Raised at: analyze
- Can be acknowledged: No (warning prints only).

**Meaning.** A managed node overrides `on_activate()` or `on_deactivate()` without calling the `rclcpp_lifecycle::LifecycleNode` base. The base call activates the managed publishers, so every `publish()` is silently dropped.

**What to do.** Chain to the base: `return rclcpp_lifecycle::LifecycleNode::on_activate(state);`.

Message (real):

```text
node 'unchained_activate_node' overrides on_activate() without calling rclcpp_lifecycle::LifecycleNode::on_activate(), so its managed publishers are never activated, so every publish() on 'unchained_output' is silently dropped. ... Add `return rclcpp_lifecycle::LifecycleNode::on_activate(state);` ...
```

## RCLLF-H006 {#rcllf-h006}

**Timer created outside the constructor or a lifecycle hook**

- Severity: warning
- Raised at: analyze
- Can be acknowledged: No (warning prints only).

**Meaning.** The node creates a timer in an ordinary method or callback. The binding binds timers once at start-up and only sees timers that already exist, so the timer is not extracted and its callback never runs in the generated program.

**What to do.** Create the timer in the constructor or a managed-lifecycle hook.

Message (template):

```text
node '<node>' creates timer '<var>' (callback '<cb>') inside '<method>', not in the constructor or a managed-lifecycle hook. The runtime's one-shot startup bind pass (rcllf_bind_node) can only observe timers that already exist by then, so this timer is not extracted into the generated system: '<cb>' never runs under lfc.
```

## RCLLF-H007 {#rcllf-h007}

**Callback in a form the analyzer cannot model**

- Severity: error
- Raised at: generate gate
- Can be acknowledged: Yes.

**Meaning.** A timer or subscription is created with a callback argument that is neither `std::bind(&Node::method, this)` nor an inline lambda written as the whole argument (for example a callback stored in a local variable first). The analyzer cannot find the callback, so no reaction is generated for it.

**What to do.** Pass the callback as `std::bind(&Node::method, this)` or an inline lambda. Acknowledging the code only skips the check: the timer or subscription gets no reaction and never fires.

Message (real):

```text
node 'talker' creates timer 'timer_' (period 1000 ms) with callback argument `publish_message`, which is neither form the analyzer can model. ...
```

## RCLLF-H008 {#rcllf-h008}

**Sleep on the node's ROS clock**

- Severity: warning
- Raised at: analyze; run
- Can be acknowledged: No (warning prints only).

**Meaning.** A callback calls `get_clock()->sleep_for()`. The node's clock follows logical time, which does not advance while a reaction runs, so the sleep never returns; rcllf stops the program with a FATAL message.

**What to do.** Use a timer for a delay, or an `RCL_STEADY_TIME` clock for a wall-clock wait.

Message (real):

```text
node 'clock_ros_sleep' calls get_clock()->sleep_for() at clock_ros_sleep_node.cpp:45. The node's clock follows LF logical time, which does not advance while a reaction runs, so inside a callback the sleep never returns and rcllf stops the program with a FATAL message. Use a timer for a delay, or an RCL_STEADY_TIME clock for a wall-clock wait.
```

## RCLLF-H009 {#rcllf-h009}

**Blocking service client**

- Severity: error
- Raised at: generate gate
- Can be acknowledged: Yes.

**Meaning.** A client waits for its response inside the callback (`spin_until_future_complete`, `future.wait_for`, `future.get`, or a loop on `spin_some`/`spin_once`, a condition variable or a flag). Under rcllf the response is a later LF event, so the wait times out on every call.

**What to do.** Use `async_send_request` with a [response callback](../start/how-it-works.md#communication-primitives). Acknowledging generates the program with the timeouts.

Message (real):

```text
node 'blocking_future_client' calls service 'process_data' and blocks on future.wait()/wait_for()/get() (call style blocking_future). Under rcllf the response is a later LF event, so a wait inside a callback times out on every call, and a wait outside any callback is never triggered. Use async_send_request with a response callback.
```

## RCLLF-H010 {#rcllf-h010}

**BoundedNearestToAnchor synchronizer admitted**

- Severity: info
- Raised at: analyze
- Can be acknowledged: No (info prints only).

**Meaning.** The node uses the rcllf `BoundedNearestToAnchor` synchronizer, not `ApproximateTime`. It is supported; each input topic needs `stamp_provenance` in `execution.yaml`.

**What to do.** Declare `stamp_provenance` for each input topic of the [BoundedNearestToAnchor synchronizer](../guides/synchronizers-and-tf2.md).

Message (template):

```text
node '<node>' synchronizer <member> uses BoundedNearestToAnchor (<params> ns), the rcllf refinement, not ApproximateTime. Each input topic needs stamp_provenance in execution.yaml.
```

## RCLLF-H011 {#rcllf-h011}

**Action server sending from its own thread**

- Severity: error
- Raised at: generate gate; run
- Can be acknowledged: Yes.

**Meaning.** An action server sends feedback or a result from a thread it starts (an `execute()` thread from `handle_accepted`, or one started in the constructor). The tag at which the send reaches the client depends on thread scheduling, and at run time the binding refuses the send (`rcllf: refused` in the log, a `refused` trace line).

**What to do.** Queue the goal in `handle_accepted` and advance it from a timer callback, as [action_example](../tutorials/services-and-actions.md) does. Acknowledging generates the program, but the thread's sends are still refused at run time.

Message (template):

```text
node '<node>' sends feedback or a result on action '<action>' from thread '<thread>', started in <where>. Under rcllf an action send needs an LF origin, so the runtime refuses a send from the node's own thread and the client never gets it. Advance goals from a timer callback.
```

## RCLLF-H012 {#rcllf-h012}

**Request sent from a service handler or response callback**

- Severity: error
- Raised at: generate gate; run
- Can be acknowledged: Yes.

**Meaning.** A service handler or a client's response callback, a method or a lambda, sends a request (`async_send_request`) or an action goal. A request is carried by the port of the timer or subscription reaction that sends it; a handler or response callback has no port, so its server would take the request in place of a later in-system one.

**What to do.** Send the request from a timer or subscription callback. If acknowledged, the binding drops the send's count at run time with a warning naming RCLLF-H012 and the response callback does not run.

Message (template):

```text
node '<node>': callback '<cb>' (<role>) sends a request or goal on '<target>'. Under rcllf a request is carried by the port of the timer or subscription reaction that sends it; ... Send it from a timer or subscription callback instead.
```

## RCLLF-H013 {#rcllf-h013}

**Endpoint created outside the constructor**

- Severity: error
- Raised at: generate gate
- Can be acknowledged: Yes.

**Meaning.** A subscription, service, client or publisher is created in an ordinary method, or in a callback lambda the constructor registers (for example inside a timer callback). The start-up pass runs once, so the endpoint is never bound and its callback never runs.

**What to do.** Create the endpoint in the constructor. Acknowledging generates the program, and the late endpoint then delivers nothing.

Message (template):

```text
node '<node>' creates <kind> '<topic>' in '<method>' (callback <cb>); under rcllf its callback never runs. Create it in the constructor.
```

## RCLLF-H014 {#rcllf-h014}

**Work in main() outside callbacks**

- Severity: error
- Raised at: generate gate
- Can be acknowledged: Yes.

**Meaning.** rcllf replaces `main()`, so a `spin_some` loop that calls a publishing node method, or a publish written in `main()`, never runs.

**What to do.** Move the work into a timer callback.

Message (real):

```text
main() of blocking_spin_client_node.cpp runs node work outside callbacks (send_request); rcllf replaces main(), so it never runs. Move it into a timer.
```

## RCLLF-H015 {#rcllf-h015}

**Endpoints in a template base class the analyzer cannot substitute**

- Severity: error
- Raised at: generate gate
- Can be acknowledged: Yes.

**Meaning.** The node's base class is a template that creates endpoints in its constructor, in a form the analyzer cannot substitute. A template base whose parameters are all types (`class Echo : public EchoBase<std_msgs::msg::Int32>`) is analysed with the node's arguments substituted. These forms are refused, and the message names which one:

- a value parameter (`template<typename MsgT, int kScale>`) or a template template parameter
- a parameter pack (`typename... Ts`)
- a base of the template that is itself a template or depends on a template parameter
- partial or explicit specialisations of the template
- members of the template defined outside the class body
- a template declared inside a class

**What to do.** Give the template type parameters only and define its members in the class body, use a non-template base class in your workspace, or create the endpoints in the derived class.

Message (template):

```text
node '<node>' inherits endpoint-creating code from template base <base> (<calls>), which cannot be analysed: <reason>. Give the template type parameters only and define its members in the class body, or use a non-template base
```

## RCLLF-H016 {#rcllf-h016}

**Ambiguous compile variant**

- Severity: error
- Raised at: generate gate
- Can be acknowledged: Yes.

**Meaning.** One source file is built into several executables with different compile definitions (an `#ifdef` selecting `main()` or the node class), and rcllf cannot tell which variant belongs to this executable.

**What to do.** Declare the selecting definition with `target_compile_definitions(<exe> PRIVATE NAME)` on that executable's target.

Message (template):

```text
<source>: <reason> (the executable's compile definitions cannot be determined, so the wrong #ifdef variant may be analyzed)
```

## RCLLF-H017 {#rcllf-h017}

**Intra-process communication**

- Severity: error
- Raised at: analyze; generate gate; start-up
- Can be acknowledged: Yes.

**Meaning.** A composable node's launch file sets `use_intra_process_comms` to true, or its source builds options with `.use_intra_process_comms(true)`. rclcpp then hands a message to a subscription in the same process without the middleware, so the message has no publisher identity for rcllf to order. The binding refuses to start a publication edge of such a node (`intra_process` start-up failure).

**What to do.** Remove the option or set it to `False` (the default). Messages between nodes of one process still use the middleware.

Message (real):

```text
composable node 'intra_process_publisher' sets extra_arguments use_intra_process_comms to True in its launch file. Under rcllf a publication must pass the middleware to have an identity, and the binding refuses to start an edge of a node with intra-process communication on. Remove the option, or set it to false.
```

## RCLLF-H018 {#rcllf-h018}

**Constructor sample on a transient_local publisher deeper than one**

- Severity: error
- Raised at: analyze; generate gate
- Can be acknowledged: Yes; the sample is then not delivered.

**Meaning.** A node publishes in its constructor, before LF time starts, on a `transient_local` publisher that a `transient_local` subscription of the system reads. rcllf delivers that sample at the start tag for a `KeepLast(1)` publisher, as stock ROS 2 delivers it to a late-joining reader, and refuses a deeper or `KeepAll` history.

**What to do.** Give the publisher a depth of 1, or publish the first value from a timer.

Message (real):

```text
node 'tl_pub' publishes on '/tl_latched' in its constructor, a transient_local KeepLast(2) publisher read by 'tl_sub'. rcllf replays a constructor sample at the start tag for KeepLast(1) only. Use a depth of 1, or publish from a timer.
```

## RCLLF-R001 {#rcllf-r001}

**Timer period unresolved**

- Severity: error
- Raised at: generate gate
- Can be acknowledged: No. Listing it in `acknowledged_hazards` does not let generation proceed.

**Meaning.** The [resolved configuration model](https://github.com/CPS-RWTH/rcllf/blob/main/docs/internals/resolved-model.md) has a timer whose period the analysis could not resolve.

**What to do.** Supply the period in the launch or source, or set `nodes.<node>.timers.<callback>.period` in `execution.yaml`, and re-run `colcon lf-generate`.

Message (template):

```text
Error: generation refused, RCLLF-R001 timer period unresolved for <node>/<callback> (period_ms is null in system.json; supply it explicitly or set nodes.<node>.timers.<callback>.period in execution.yaml)
```

## RCLLF-R002 {#rcllf-r002}

**tf2 or take() mechanism unresolved**

- Severity: error
- Raised at: generate gate
- Can be acknowledged: Yes; generation then proceeds without making tf2 deterministic.

**Meaning.** A node depends on `tf2` or on `take()` in a way the resolved model cannot make deterministic. The subcodes, each explained under [What generation refuses](../guides/synchronizers-and-tf2.md#what-generation-refuses), are `tf2_direct_lookup`, `tf2_blocking_lookup`, `tf2_listener_unadmitted`, `tf2_clock_mismatch`, `tf2_stamp_mismatch` and `tf2_stamp_unknown`.

**What to do.** Fix the cause the subcode names, for example declare the external topic with `anchor: stamp`, or acknowledge to continue as unsupported.

Message (template, one subcode shown):

```text
Error: generation refused, RCLLF-R002 tf2_clock_mismatch: '<topic>' reaches a TransformListener from outside the system with no declared stamp provenance; declare it in execution.yaml external_topics with 'anchor: stamp' (or list RCLLF-R002 in acknowledged_hazards to proceed as unsupported)
```

## RCLLF-R003 {#rcllf-r003}

**Resolved model stale**

- Severity: error
- Raised at: start-up (run gate); `python3 -m colcon_lf.resolved_model check`
- Can be acknowledged: No.

**Meaning.** `resolved_model.json` is missing, or an input file (such as `system.json` or `execution.yaml`) changed after it was written.

**What to do.** Re-run `colcon lf-generate`.

Message (real):

```text
Error: RCLLF-R003 resolved model stale: resolved_model.json missing at <path>; re-run colcon lf-generate
```

## RCLLF-R004 {#rcllf-r004}

**Second server of an in-system service**

- Severity: error
- Raised at: run
- Can be acknowledged: No (a run refusal, not a generation check).

**Meaning.** A server outside the system serves a service that an in-system server also serves, so it would answer in-system requests too. The binding checks when it binds the server and again at most once a second while serving. Clients outside the system are allowed: they are served at once and counted in `external_requests` of the `rcllf_service_stats` line.

**What to do.** Stop the other server or rename the service.

Message (template):

```text
RCLLF-R004: service '...' has N servers on the graph but M in-system ... Refusing to run.
```
