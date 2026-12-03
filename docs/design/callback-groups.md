# Callback Groups

A ROS 2 callback group tells the executor which callbacks may run at the same time.
Under rcllf the LF scheduler runs every callback as a reaction, and the generator turns
each callback group into LF reactors, so that the callbacks that may overlap under a
`MultiThreadedExecutor` may overlap under rcllf too. One rule differs by design: a callback runs at
most once at a time, also in a Reentrant group.

## How a group maps to reactors

Every node becomes a [node reactor](lf-generation.md#node-structure), and each callback
group becomes one or more reactors inside it.

| ROS 2 group | Reactors | Effect |
|---|---|---|
| `MutuallyExclusive` | One reactor for the group. All callbacks of the group are reactions of this reactor. | LF never runs two reactions of one reactor at the same time, so the callbacks of the group never overlap. At a shared tag they run in the order of declaration. |
| `Reentrant` | One reactor for each timer and each subscription callback of the group. | The callbacks of the group can run in parallel with each other. |
| No group given | One reactor, `<Class>_DefaultGroup`, for every timer, subscription, service and action without an explicit group. | The same as `MutuallyExclusive`, like the default callback group of rclcpp. |

Service and action callbacks go into reactors by a rule of their own:

| Group | Where service and action reactions go |
|------------|--------------------------------------|
| `MutuallyExclusive`, or no group given | Into the reactor of the group, next to its timers and subscriptions. |
| `Reentrant` | Into one extra reactor per group, `<Class>_<Group>Sa`. Its reactions never overlap. The request, response, goal, feedback and result reactions of a service or an action share state, so they stay in one reactor. |

## One run of a callback at a time { #the-self-concurrency-restriction }

A Reentrant group in ROS 2 also lets one callback run twice at the same time, for
example the same subscription callback on two threads with two messages. In LF a
reaction runs at most once per tag, and a reactor runs one of its reactions at a time.
Each callback is one reaction in one reactor, so it runs at most once at a time, and a
callback with two messages handles them one after the other.

The generator prints a warning for every callback of a Reentrant group:

```text
UserWarning: Node 'CallbackGroupNode': reentrant callback 'timer_reentrant1a_callback' cannot be invoked concurrently with itself under LF (reactor instances are singletons). If parallel self-invocation is required, declare a reactor bank in your .lf source. See docs/design/callback-groups.md#reactor-bank-escape-hatch.
```

### Several copies of one callback { #reactor-bank-escape-hatch }

To run several copies of one callback in parallel, LF offers a reactor bank:
`workers = new[4] Worker()` creates four instances of one reactor, and different
instances can run in parallel at one tag. rcllf generates one instance per reactor, so
a bank means editing the generated `.lf` file by hand, and every `colcon lf-generate`
run overwrites that file. The callback must then also work as one of several instances
and keep no member variable that all instances share.

## When callbacks run in parallel

Two callbacks in different reactors run in parallel when both of these hold.

- The program has two or more LF worker threads. The key
  [`workers`](../features/execution-config.md#workers) sets the number. When it is
  unset, the LF runtime picks the number from the cores of the host and the shape of
  the program.
- No connection orders the two reactions at that tag. A reaction that reads what
  another one writes always runs after it.

Two reactors behave like two callback groups under a `MultiThreadedExecutor`. The
order of two callbacks that run in parallel is not fixed, and it can differ between
two runs. Member variables that both callbacks use need the same protection as under a
`MultiThreadedExecutor`. The tag of each callback is fixed, and so is the order of two
callbacks that a connection links, by the
[rule for ties at one tag](architecture.md#ties-at-the-same-logical-tag).

## Next

- [Example 8, Callback Groups](../examples/callback-group-example.md) generates and
  runs a node with one MutuallyExclusive group and two Reentrant groups.
- [The Generated Program](lf-generation.md) describes the reactions inside the
  reactors.
