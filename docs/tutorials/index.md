# Tutorials

The tutorials run eleven example packages from `packages/src/`, each as stock ROS 2 and
under rcllf, and compare the output and the generated files. Each package adds one
ROS 2 construct to the ones before it, in a system small enough to read. Together they
cover every construct that rcllf converts. Read them in this order:

| # | Tutorial | Packages | What you see under rcllf |
|---|---|---|---|
| 1 | [Your first run, step by step](first-run.md) | `pubsub_example` | the four steps of `colcon lf` one at a time, and the files each step writes |
| 2 | [Timers, topics, parameters](basics.md) | [`timer_example`](basics.md#timer_example), [`pubsub_example`](basics.md#pubsub_example), [`parameter_example`](basics.md#parameter_example) | a wall timer becomes an LF timer with the same period and the same first tick; every publish is followed by its delivery at the same logical time; a node gets the same parameter values |
| 3 | [Services and actions](services-and-actions.md) | [`service_example`](services-and-actions.md#service_example), [`action_example`](services-and-actions.md#action_example) | request, handling and response run at one logical time, in this order; an action gives the same feedback and result in every run |
| 4 | [Lifecycle, components, callback groups](node-structure.md) | [`lifecycle_example`](node-structure.md#lifecycle_example), [`component_example`](node-structure.md#component_example), [`callback_group_example`](node-structure.md#callback_group_example) | the program activates a lifecycle node before it starts the node's timer; it loads a component itself, without a container process; callbacks of a MutuallyExclusive group never overlap |
| 5 | [Sensor fusion](sensor-fusion.md) | [`fusion_example`](sensor-fusion.md#fusion_example) | each `message_filters` synchronizer forms the same pairs in every run |
| 6 | [Full systems](full-systems.md) | [`system_bringup`](full-systems.md#system_bringup), [`brake_fusion`](full-systems.md#brake_fusion) | a whole launch tree becomes one program with the same node names; a simulated vehicle stops at the same position in every run |

## Run an example { #running-examples }

The examples run in the dev container that the [Quickstart](../start/quickstart.md)
sets up. Inside it, run a package as stock ROS 2 and under rcllf:

```bash
cd packages && source install/setup.bash
ros2 launch <package> <launch file>                        # stock ROS 2
colcon lf --package <package> && source install/setup.bash
ros2 lf launch <package> <launch stem>                     # under rcllf
```

The launch stem is the name of the launch file without `.launch.py`.

The first start of the dev container builds the rcllf runtime and six of the example
packages: `timer_example`, `pubsub_example`, `service_example`, `lifecycle_example`,
`fusion_example` and `brake_fusion`. To build another package, name it in
[`ENTRYPOINT_PACKAGES`](../start/install.md#build-settings) when you start the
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
| `fanin_order_example` | two publishers into one subscription, run in [Two publishers, one subscriber](../start/how-it-works.md#two-publishers-one-subscriber) | `ros2 launch fanin_order_example gg.launch.py` |
| `multi_service_example` | one server node with two services of different types, and a client that calls both | `ros2 launch multi_service_example bringup.launch.py` |
| `reentrant_fanout_example` | a subscription in a Reentrant group. Under stock ROS 2 its callback runs several times at once, under rcllf one run at a time | `ros2 launch reentrant_fanout_example bringup.launch.py` |
| `action_example`, other launch files | more action cases, listed under [Other launch files](services-and-actions.md#other-launch-files) | `ros2 launch action_example cancel.launch.py` |
| `action_full_example` | an action server that sends feedback from a thread of its own. rcllf refuses it with [RCLLF-H011](../reference/diagnostic-codes.md#rcllf-h011) | `ros2 launch action_full_example bringup.launch.py` |
| `handle_matching_example` | two subscriptions of one node on the same topic, and callbacks given as lambdas | `ros2 launch handle_matching_example twin_sub.launch.py` |
| `tf2_acq_example` | the example of the tf2 lookups in [Use synchronizers and tf2](../guides/synchronizers-and-tf2.md) | `ros2 launch tf2_acq_example bringup.launch.py` |
| `sync_oracle_showcase` | the test system of the `message_filters` synchronizers in [Use synchronizers and tf2](../guides/synchronizers-and-tf2.md) | `ros2 launch sync_oracle_showcase corpus.launch.py` |
| `bna_example` | the example of the BoundedNearestToAnchor synchronizer in [Use synchronizers and tf2](../guides/synchronizers-and-tf2.md) | `ros2 launch bna_example bringup.launch.py` |
| `external_send_example` | callbacks on [external topics](../guides/external-topics.md) that send a service request or an action goal, and a lifecycle node that subscribes to an external topic. You publish the topics with `ros2 topic pub` | `ros2 lf launch external_send_example bringup` |
| `stamped_input_example` | an external topic [anchored at `header.stamp`](../guides/external-topics.md#anchoring-a-topic-at-headerstamp): each message runs at a tag computed from its stamp, not from its arrival. The `replay` launch records a run and replays it | `ros2 lf launch stamped_input_example bringup` |
| `actuation_late_example` | a 10 Hz actuator command with an [output deadline](../reference/execution-yaml.md#publishers-output-deadline). Two slow ticks publish late; rcllf reports them as `actuation_late` and publishes them anyway | `ros2 lf launch actuation_late_example bound` |
| `self_loop_example` | a node that subscribes to the topic it publishes. Under rcllf each value is delivered once, in order | `ros2 lf launch self_loop_example bringup` |
| `fixtures/maxwait_chain_fixture` | a three-node timer chain for the [cutoff of a wait](../guarantees/delivery.md#counting-the-cutoff-from-the-tag). An environment variable stalls the first node once, and its README shows which samples miss their cutoff | see its `README.md` |

