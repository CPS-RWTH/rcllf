# Examples

The examples are eleven ROS 2 packages in `packages/src/`. Each adds one ROS 2
construct to the ones before it, so they are numbered in reading order. Every example
runs its package as stock ROS 2 and under rcllf and compares the output and the
generated files. Together they cover every construct that rcllf converts, each in a
system small enough to read. They run in the dev container that
[Getting Started](../getting-started/index.md) sets up.

| # | Example | ROS 2 construct | What to look for under rcllf | Built at first start |
|---|---|---|---|---|
| 1 | [Timers](timer-example.md) (`timer_example`) | a wall timer | the timer becomes an LF timer with the same period and the same first tick | yes |
| 2 | [Publish and Subscribe](pubsub-example.md) (`pubsub_example`, the package of Getting Started) | a topic between two nodes | every publish is followed by its delivery at the same logical time | yes |
| 3 | [Parameters](parameter-example.md) (`parameter_example`) | a parameter file in the launch file | the node gets the same parameter values | no |
| 4 | [Services](service-example.md) (`service_example`) | a service with a client and a server | request, handling and response run at one logical time, in this order | yes |
| 5 | [Actions](action-example.md) (`action_example`) | an action with goal, feedback and result | the same feedback and result in every run; the server sends feedback and results from its callbacks | no |
| 6 | [Lifecycle Nodes](lifecycle-example.md) (`lifecycle_example`) | a managed lifecycle node | the generated program configures and activates the node before it starts the node's timer | yes |
| 7 | [Components](component-example.md) (`component_example`) | a composable node | the generated program loads the component itself, without a container process | no |
| 8 | [Callback Groups](callback-group-example.md) (`callback_group_example`) | MutuallyExclusive and Reentrant groups | callbacks of a MutuallyExclusive group never overlap, Reentrant callbacks may, and one callback never runs in parallel with itself | no |
| 9 | [Sensor Fusion](fusion-example.md) (`fusion_example`) | two `message_filters` synchronizers | each synchronizer forms the same pairs in every run | yes |
| 10 | [A Multi-Package System](system-bringup.md) (`system_bringup`) | a launch file that includes other packages | the whole launch tree becomes one program with the same node names | no |
| 11 | [Closed Loop with a Simulator](brake-fusion.md) (`brake_fusion`) | eight nodes and a simulated vehicle | the vehicle stops at the same position in every run | yes |

## Run an example { #running-examples }

Run a package as stock ROS 2 and under rcllf inside the dev container:

```bash
cd packages && source install/setup.bash
ros2 launch <package> <launch file>                        # stock ROS 2
colcon lf --package <package> && source install/setup.bash
ros2 lf launch <package> <launch stem>                     # under rcllf
```

The launch stem is the name of the launch file without `.launch.py`. The first start of
the dev container builds the rcllf runtime and the packages marked "yes" in the table.
To build another package, name it in
[`ENTRYPOINT_PACKAGES`](../reference/docker.md#build-settings) when you start the
container. The start then builds that package and the packages it depends on:

```bash
docker compose run --rm -e ENTRYPOINT_PACKAGES="action_example" dev
```

- Several packages are separated by spaces. `ENTRYPOINT_PACKAGES=all` builds every
  package.
- A package that was built once stays in the workspace, so a later start with another
  selection adds to it.

## More packages in the workspace

`packages/src/` holds these packages besides the eleven examples:

| Package | What it is | Start it with |
|---|---|---|
| `custom_interfaces` | the message, service and action types of the examples. It has no nodes, so rcllf generates nothing for it | built as a dependency |
| `fanin_order_example` | two publishers into one subscription, run in [step 4 of the Quickstart](../getting-started/index.md#4-two-publishers-one-subscriber) | `ros2 launch fanin_order_example gg.launch.py` |
| `multi_service_example` | one server node with two services of different types, and a client that calls both | `ros2 launch multi_service_example bringup.launch.py` |
| `reentrant_fanout_example` | a subscription in a Reentrant group. Under stock ROS 2 its callback runs several times at once, under rcllf one run at a time | `ros2 launch reentrant_fanout_example bringup.launch.py` |
| `action_example`, other launch files | more action cases, listed under [Other launch files](action-example.md#other-launch-files) | `ros2 launch action_example cancel.launch.py` |
| `action_full_example` | an action server that sends feedback from a thread of its own. rcllf refuses it with [RCLLF-H011](../reference/diagnostic-codes.md#rcllf-h011) | `ros2 launch action_full_example bringup.launch.py` |
| `handle_matching_example` | two subscriptions of one node on the same topic, and callbacks given as lambdas | `ros2 launch handle_matching_example twin_sub.launch.py` |
| `tf2_acq_example` | the example of [tf2 Lookups](../features/tf2.md) | `ros2 launch tf2_acq_example bringup.launch.py` |
| `sync_oracle_showcase` | the test system of [message_filters Synchronizers](../features/message-filters.md) | `ros2 launch sync_oracle_showcase corpus.launch.py` |
| `bna_example` | the example of the [BoundedNearestToAnchor Synchronizer](../features/bna-synchronizer.md) | `ros2 launch bna_example bringup.launch.py` |


## Next

Start with [Timers](timer-example.md): one node whose wall timer becomes an LF timer.
