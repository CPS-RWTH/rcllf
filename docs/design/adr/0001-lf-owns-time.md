# Decision: LF Owns Time (ADR 0001)

**Date:** 2026-04-20  
**Status:** Accepted

## Context

The LF executor replaces the ROS 2 executor's `spin()` with the reactor-c
scheduler. reactor-c owns logical time: it fires reactions at tags computed from
timer periods and `after` delays, and logical time advances from tag to tag, not
with the wall clock.

ROS 2 nodes call `Node::now()` internally (for example for message stamps) and
occasionally in user code. By default `rclcpp::Clock(RCL_ROS_TIME)` returns
wall time. Left that way:

- `Node::now()` returns wall time while LF logical time advances
  independently.
- Any callback that makes a scheduling decision from `now()` reintroduces
  the non-determinism LF removes.
- Under load, wall time and logical time diverge, and the divergence is
  application-visible.

The alternative, publishing LF logical time on the `/clock` topic and setting
`use_sim_time=true` on every node so that `rclcpp::Clock` subscribes to it, was
rejected for the reasons listed under [Consequences](#consequences).

## Decision

**LF is the sole time authority.**

1. `rclcpp::Clock(RCL_ROS_TIME)` of every node in the LF-controlled process
   returns the logical time of the current tag, set in memory, without going
   through a `/clock` topic.
2. `packages/lf-frame/ros2_lf_binding/src/time_source.cpp` binds the clocks, as
   described under
   [Amendment 2026-10-09](#amendment-2026-10-09-how-node-clocks-are-actually-bound):
   a non-component node's clock gets a ROS time override set to the current tag
   before each reaction, and a component gets `use_sim_time=true` with a `/clock`
   reader that no executor spins and that the binding feeds in memory. The record
   as accepted on 2026-04-20 planned a custom `LFTimeSource : public
   rclcpp::TimeSource` instead; that class was never built.
3. `std::chrono::steady_clock` and `RCL_STEADY_TIME` keep wall-clock time. User
   contract: callbacks use steady time for diagnostics (latency measurement, debug
   prints) and never for scheduling decisions.
4. Logical time reaches the node clocks in memory. As first decided, no `/clock`
   topic existed at all; the amendments of 2026-04-25 and 2026-10-09 add an
   observability-only `/clock` publisher and one unspun `/clock` reader per
   component, which the binding feeds in memory.
5. Only reactor-c fires ROS 2 timers. As first decided, the binding cancelled
   every timer after node construction; it now leaves matched timers armed, since
   no executor spins a bound node, so a user's `cancel()` and `reset()` keep their
   meaning ([binding reference](../../reference/ros2-lf-binding.md)).
6. DDS deadline QoS counts wall-clock time, so its deadlines do not follow logical
   time. Nodes that rely on deadline-QoS callbacks for behaviour must be rewritten
   or run outside LF.

## Consequences

**Accepted:**
- `Node::now()` returns logical time. Two reactions at the same tag see
  identical `now()` values, consistent and deterministic.
- Timer co-scheduling (all LF timers sharing a common logical origin T=0)
  is an LF language-level guarantee.
- No extra DDS traffic for time. No round-trip latency between LF scheduler
  and `rclcpp::Clock`.

**Rejected alternative, `/clock` publication:**
- Splits time authority: LF controls logical time but `rclcpp::Clock` reads
  from a DDS topic. Under load, subscribers lag the publisher by at least one
  DDS round-trip. Different nodes read slightly different "current" times.
- Requires every node to have `use_sim_time=true` plumbed via launch args,
  adding configuration surface.
- The ordering guarantee would become conditional on the DDS round-trip
  staying within the clock-topic QoS deadline.

**Known limitations:**
- `steady_clock::now()` in user callbacks is wall-clock. A timer that a callback
  creates at run time with `create_wall_timer`, for example from a timeout computed
  with `steady_clock`, is not registered with reactor-c. All timers must therefore
  be created in the constructor or a managed-lifecycle hook; the analyzer reports
  any other timer as [RCLLF-H006](../../reference/diagnostic-codes.md#rcllf-h006).
- Third-party packages that internally poll `RCL_STEADY_TIME` for their own
  scheduling (for example `rcl_timer_is_ready` checks) are unaffected by this ADR,
  since no executor spins their timers.

## Amendment 2026-04-25, Optional /clock publication for observability

The original decision rejected /clock because it would split *time authority*:
in-process consumers reading time via DDS would see stale values compared with
LF's in-memory override. That still holds for in-process consumers.

This amendment adds *observability-only* /clock and /lf_clock publication,
gated by the `ROS2_LF_CLOCK_PUBLISH` environment variable (default `on_change`,
also `off` and `every_reaction`).

- In-process clock authority is unchanged. `g_lf_clock` continues to be
  driven by `rcl_set_ros_time_override` directly from `lf_time_advance_ros_clock`.
  Component nodes loaded by `LFComponentManager` do NOT subscribe to /clock.
- /clock and /lf_clock exist only for **external observers**: rosbag, rqt,
  plotjuggler, out-of-process diagnostic nodes.
- The publisher is a single runtime-owned node (`"lf_clock_publisher"`) with
  one publisher for each topic. No user node or generated reactor publishes time.

In-process consumers keep reading time from memory, so the split-authority risk of
the original decision does not arise: no in-process consumer is told to use_sim_time
against /clock under LF control.

## Amendment 2026-10-09, How node clocks are actually bound

The mechanism in Decision item 2 was never wired up.
`g_lf_clock` followed LF time, but every node read its own `RCL_ROS_TIME`
clock, so `Node::now()` returned physical time inside reactions. The decision
stands. The mechanism is now as follows.

- **Non-component nodes** pass through `ros2_lf_register_node()`, which hands
  `node->get_clock()` to the binding. The binding enables the ROS time override
  on that clock and sets it to the current tag before every reaction, together
  with `g_lf_clock`. Timers created on the node clock share its handle and
  follow too.
- **Component nodes** are only visible type-erased. `LFComponentManager`
  overrides `create_node_options()` to force `use_sim_time=true` and turn the
  TimeSource clock thread off. The node's TimeSource then owns a `/clock`
  subscription that no executor spins. Before every reaction the binding hands
  that subscription a `rosgraph_msgs/Clock` message in memory, which sets
  every clock attached to the TimeSource. No DDS sample is ever taken from
  it, so the split-authority race described above cannot occur.
- A non-component node whose own parameters set `use_sim_time=true` is taken
  off `/clock` at registration. The binding sets `use_sim_time=false` and
  hands the TimeSource the matching parameter event in memory, so it joins
  its clock thread and drops its `/clock` subscription. If that fails, the
  node is refused.
- A component whose TimeSource cannot be attached is unloaded and its load
  fails.
- The binding takes each clock's own mutex, the one the TimeSource holds,
  whenever it sets the clock.
- The binding sets the start tag in `ros2_lf_bind_node()`, before lifecycle
  callbacks run. Before the first tag, `now()` returns 0.

The 2026-04-25 statement that component nodes do not subscribe to `/clock` is
superseded. They hold an unspun reader, and the binding excludes it from
reaction dispatch.

**Not covered.** `rclcpp::Clock` objects a node creates itself, steady and
system clocks, waits on ROS time inside a reaction (they would block, since
time does not advance within a tag). Only the first LF environment's tag is
used.

## Amendment 2026-10-11, Clock uses that rcllf refuses or reports { #amendment-2026-10-11-clock-uses-rcllf-refuses-or-reports }

The decision stands. ROS time follows LF logical time for every node clock the
binding attaches. The cases the 2026-10-09 amendment left open now each have an
explicit answer. A clock gate compiled into every generated executable
(`clock_gate.cpp`, next to the publication gate) sees `rclcpp::Clock::now()`,
`rclcpp::Clock::sleep_until()`, `rcl_clock_add_jump_callback()` and
`rcl_clock_fini()`. A clock counts as attached only when the binding attached
it by its own call (`g_lf_clock` and `ros2_lf_attach_node_clock()`), and
`rcl_clock_fini()` forgets it.

The gate refuses what it can identify reliably and fails open, letting the call
through, everywhere else, because stopping a working program is worse than missing a
rare mistake. Each row marked "not covered, fails open" gives its reason.

| Case | Answer |
|---|---|
| Sleep on ROS time inside a reaction (`sleep_for`, `sleep_until`) on a clock the binding attached | Refused. The program stops with a FATAL message naming the node and callback, instead of hanging. The analyzer reports the call as [RCLLF-H008](../../reference/diagnostic-codes.md#rcllf-h008) (sleep on the node's ROS clock). |
| Not covered, fails open: sleep on ROS time inside a reaction on a component's clock (fed through its TimeSource) | Not refused, so it hangs as it would without the gate. The binding feeds the component's TimeSource and never holds its clocks, so it has no sign that a clock is LF driven. A clock that stands still for a while may still move later, so a stall alone does not prove it. The analyzer reports the call as RCLLF-H008. |
| Not covered, fails open: sleep on ROS time in a constructor | The gate cannot tell the constructed node's own clock from another node's clock reliably, and a node built after LF time started would see its clock move. The sleep is allowed. The analyzer still reports it as RCLLF-H008. |
| Sleep on a steady or system clock, or on ROS time from a thread the node starts itself | Allowed. The user thread waits for logical time and returns. |
| A thread already sleeping on ROS time when the binding attaches the clock | Allowed. Nothing is checked at attach time. |
| A clock destroyed, then another built at the same address | The gate forgets a clock in `rcl_clock_fini()`, so the new clock is judged on its own. |
| A `RCL_ROS_TIME` clock the node builds itself, override off | Not driven. The first read inside each callback logs an ERROR that names the node and callback. The value stays the clock's own. A sleep on it is allowed. |
| Not covered, fails open: a `RCL_ROS_TIME` clock whose override the node enables and drives itself | Not driven, and its reads are not reported. The gate cannot tell it from a component's clock, which LF time drives. A sleep on it is allowed. |
| `now()` in a constructor, before the first tag | Not driven, since no start time exists yet. A WARN once per node states the value returned (0 for a component, physical time for a registered node). |
| A forward jump handler added to a clock the binding attached, rclcpp or raw rcl | Refused when it is added. The callback rcl adds for each timer and the handler `sleep_until()` adds for itself are exempt. LF time jumps forward at every tag, so the handler would run on an LF worker outside the node's reactions. Backward and clock-change handlers (tf2_ros::Buffer) stay allowed. |
| Not covered, fails open: a forward jump handler added before the binding attaches the clock | Not refused. Finding it at attach time means reading rcl's handler array, which rcl offers no synchronised reader for. |
| Not covered, fails open: a forward jump handler on a component's clock | Not refused. The binding feeds the component's TimeSource and never holds its clocks, so it cannot name them when the handler is added. |
| The unspun `/clock` reader of each component | Driven. It is the in-memory channel described above, one reader per component. |
| An LF program with several environments (enclaves) | Refused when time first advances. The generator never emits enclaves. |
