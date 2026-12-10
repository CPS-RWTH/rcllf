# external_send_example

Callbacks on topics from outside the system that send a service request or an action
goal, and a lifecycle node that subscribes to an outside topic. No node of the launch
publishes these topics; you publish them with `ros2 topic pub`. Each
`lf/<stem>.execution.yaml` declares them in `external_topics`
([External topics](../../../docs/guides/external-topics.md)).

| Launch | Nodes | External topics |
|---|---|---|
| `bringup` | `external_request` sends a `process_data` request per `/ext_request` message (`std_msgs/Float64`); `external_goal` sends an `analyze` goal per `/ext_goal` message (`std_msgs/Int32`). The servers are `service_server_node` of `service_example` and `action_server_node` of `action_example` | `/ext_request`, `/ext_goal` |
| `lifecycle` | `lifecycle_listener` subscribes to `/lifecycle_input` (`std_msgs/String`) on configure and drops the subscription on cleanup | `/lifecycle_input` |

## Run

Inside the dev container, from `packages/`:

```bash
colcon lf --package external_send_example
source install/setup.bash
ros2 lf launch external_send_example bringup
```

In a second shell:

```bash
ros2 topic pub --once -w 1 /ext_request std_msgs/msg/Float64 "{data: 4.0}"
ros2 topic pub --once -w 1 /ext_goal std_msgs/msg/Int32 "{data: 5}"
```

`external_request` logs `Sending request: sum of 4.0, 1.0, 2.0` and then
`Result: 7.00, success=true`; `external_goal` logs `Sending goal: num_samples=5` and
then the goal result.

The lifecycle node waits for its transitions, as in a stock ROS 2 run
(`auto_transition: false`):

```bash
ros2 lf launch external_send_example lifecycle
# second shell
ros2 lifecycle set /lifecycle_listener configure
ros2 lifecycle set /lifecycle_listener activate
ros2 topic pub --once -w 1 /lifecycle_input std_msgs/msg/String "{data: hello}"
```

`configure` creates the subscription, and the binding binds its reaction then. The node
logs `Received: 'hello'`. Under rcllf a node that is not active runs no callback
([Lifecycle nodes](../../../docs/guides/change-your-code.md#lifecycle-nodes)): a message
published after `configure` and before `activate` is taken and dropped. Under stock
ROS 2 the callback also runs in the inactive state.
