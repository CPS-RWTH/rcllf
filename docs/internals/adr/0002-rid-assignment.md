# Decision: Reaction IDs (ADR 0002)

**Date:** 2026-04-21  
**Status:** Accepted

## Context

A reaction ID (RID) is the integer by which a reaction of the generated program names
the ROS 2 callback it runs. Two independently compiled artefacts of the generated
program use it:

1. **The `.lf` source** (and the C++ it compiles into): reaction bodies call
   `ros2_lf_invoke_timer(self, RID_X)` where `RID_X` is a compile-time integer.
2. **`ros2_lf_binding`**: at runtime, `ros2_lf_bind_node` populates
   `g_handle_table[RID_X]` with the live ROS 2 timer or subscription handle.

Both must agree on which integer refers to which (node, callback) pair. When they
disagree, for example because `system.json` was regenerated with a different node
order, the reaction fires the wrong callback or a null handle.

## Decision

**RIDs are assigned once, deterministically, from `system.json`, and must not
change unless `system.json` changes.**

### Assignment algorithm

1. Iterate `system.json` nodes in the order they appear in the file
   (extraction preserves the launch-file declaration order).
2. Within each node, iterate its reactions in declaration order:
    1. the egress flush reactions of cross-federate edges;
    2. the timer callbacks, then the subscription callbacks (the default
       `reaction_order: timers_first`; `subscriptions_first` swaps the two), each in
       C++ source order (libclang AST pre-order, the order `clang_parser.py` visits
       declarations);
    3. the service and action callbacks.
3. Assign the next available integer, starting from 0. A class with two or more
   instances gets one RID range per instance.

The record as accepted on 2026-04-21 put all callbacks of a node in C++ source order;
v0.1.2 corrected step 2 to the order the generator uses. The RIDs of a node therefore
depend on `system.json` and on `reaction_order`.

The generator writes the mapping as `#define RID_<NodeClass>_<callback>` macros in
`ros2_lf_reaction_ids.h` and as `RidEntry` registrations in
`ros2_lf_reaction_ids_init.cpp`. For `pubsub_example` the header reads:

```c
#define RID_PublisherNode_timer_callback 0
#define RID_SubscriberNode_topic_callback 1

#define RID_COUNT 2
```

### Stability guarantee

Given the same `system.json` (same node list, same order, same callback lists) and
the same `reaction_order`, re-running `colcon lf-generate` produces identical RID
values. The RIDs change if and only if:

- a node is added, removed, or reordered in `system.json`;
- a callback is added, removed, or reordered within a node's C++ source;
- `reaction_order` changes.

When the RIDs change, regenerate both `ros2_lf_reaction_ids.h` and
`ros2_lf_reaction_ids_init.cpp` and rebuild `lf_generated_<package>_<stem>`. The binding
library (`ros2_lf_binding.so`) holds no RIDs and keeps its build.

### `RID_COUNT`

`RID_COUNT` is the total number of (node, callback) pairs. It sizes
`g_handle_table`:

```c
#define RID_COUNT  3   // example: 1 timer + 2 subscriptions
```

The generated init file calls `resize_handle_table(RID_COUNT)` during static
initialization, before `main()`.

## Consequences

**Accepted:**

- RIDs are small integers, so `g_handle_table` is a flat vector with O(1) lookup,
  no hashing, no string comparison at reaction-dispatch time.
- Regeneration is cheap and deterministic.
- The macro names (`RID_<NodeClass>_<callback>`) name the callback in generated
  reaction bodies.

**Known limitations:**

- RID stability depends on extraction determinism. If `clang_parser.py`
  iterates declarations in a platform-dependent order, RIDs could differ
  between machines. In practice, libclang's AST pre-order is deterministic
  for a given source file.
- The RID table carries no version. A binary built against an old
  `ros2_lf_reaction_ids.h`, run with the registrations of a new
  `ros2_lf_reaction_ids_init.cpp`, dispatches to the wrong callbacks. When a node
  class is missing, the binding logs the warning `ros2_lf_bind_node: no loaded node
  matches class '...'` and keeps running.
