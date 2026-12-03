# Actions

`action_example` has a client node that sends a goal to an action server and receives
feedback for each step of the goal and then the result. Under rcllf the goal, cancel
and result callbacks of the server and its step timer run as LF reactions. The client
gets the same feedback and the same result at the same logical times in every run. For
this, rcllf requires every action server to send feedback and results from its
callbacks.

## What the package holds

**Server node** (`ActionServerNode`):

- An action server on `analyze` with the type `custom_interfaces::action::Analyze`.
- Goal, cancel and accepted callbacks. `handle_accepted` only puts the goal into a
  queue.
- A 100 ms step timer that advances every active goal by one sample. A step publishes
  feedback and appends one value to the result. It ends a goal as succeeded after the
  last sample, or as canceled when the client asked for it.
- A pre-shutdown callback that aborts every active goal.

**Client node** (`ActionClientNode`):

- A 2 s timer sends one goal to `analyze`.
- When the server accepts the goal, the client creates a 3 s timer that would cancel
  it. This goal finishes after 1 s, so the cancel timer never fires in this example.
- The client logs feedback and the result, then calls `rclcpp::shutdown()`.

```text
ActionClientNode --[analyze: Analyze]--> ActionServerNode
```

## What your action server must do

An action server under rcllf sends feedback and results from a callback. This server
sends them from its step timer:

```cpp
void ActionServerNode::handle_accepted(const std::shared_ptr<GoalHandleAnalyze> goal_handle)
{
  // ...
  goals_.push_back({goal_handle, goal_handle->get_goal()->num_samples, 0, result});
}

step_timer_ = this->create_wall_timer(100ms, std::bind(&ActionServerNode::step_goals, this));
```

The Generate step refuses a server that sends from a thread of its own with
[RCLLF-H011](../reference/diagnostic-codes.md#rcllf-h011), because the logical time
at which such a send reaches the client would depend on thread scheduling. The usual
case is an `execute()` thread that `handle_accepted` starts.

## Run with stock ROS 2

The default container start builds only the examples marked "yes" in the
[overview](index.md). Select this package with `ENTRYPOINT_PACKAGES`:

```bash
docker compose run --rm -e ENTRYPOINT_PACKAGES="action_example" dev \
  ros2 launch action_example bringup.launch.py
```

```text
[action_server_node-1] [INFO] [...] [action_example.action_server]: Action server ready on 'analyze'
[action_client_node-2] [INFO] [...] [action_example.action_client]: Sending goal: num_samples=10, analysis_type='statistical'
[action_server_node-1] [INFO] [...] [action_example.action_server]: Received goal: num_samples=10, analysis_type='statistical'
[action_client_node-2] [INFO] [...] [action_example.action_client]: Goal accepted by server, will cancel in 3s
[action_client_node-2] [INFO] [...] [action_example.action_client]: Feedback: samples_processed=0, progress=0.0%
...
[action_client_node-2] [INFO] [...] [action_example.action_client]: Feedback: samples_processed=9, progress=90.0%
[action_server_node-1] [INFO] [...] [action_example.action_server]: Goal succeeded
[action_client_node-2] [INFO] [...] [action_example.action_client]: Result: success=true, results=[0, 1.1, 2.2, 3.3, 4.4, 5.5, 6.6, 7.7, 8.8, 9.9]
[INFO] [action_client_node-2]: process has finished cleanly [pid ...]
```

Two seconds after the start the client sends a goal. The server reports ten steps
100 ms apart, and the client prints the result. The client process then exits. The
server keeps running until Ctrl+C.

## Run under rcllf

Start the dev container with the same selection and without the `ros2 launch` line.
Inside it:

```bash
cd packages
colcon lf --package action_example && source install/setup.bash
ros2 lf launch action_example bringup
```

The Analyze step prints `2 nodes` for `bringup.launch.py` and this warning:

```text
    ! [WARNING] RCLLF-H006 (1 occurrence)
      node '/action_example/action_client' creates timer 'cancel_timer_' (callback 'cancel_timer_callback') inside 'goal_response_callback', not in the constructor or a managed-lifecycle hook. [...] 'cancel_timer_callback' never runs under lfc.
```

[RCLLF-H006](../reference/diagnostic-codes.md#rcllf-h006) reports a timer that a node
creates inside a callback, here the client's cancel timer. rcllf binds the timers that
a node creates in its constructor or in a lifecycle hook, so the callback of a timer
created in a callback never runs. "Under lfc" in the message means in the generated
program.

The program binds the callbacks of both nodes and then gives the same feedback and
result as the stock run:

```text
Launching LF-controlled system: action_example/bringup
  Package: lf_generated_action_example_bringup
  Launch file: lf_bringup.launch.py
...
[Bringup-1] [INFO] [...] [ros2_lf_binding]: Bound action_goal_send RID 4 (ActionClientNode::send_goal, period 2000000000 ns)
[Bringup-1] [INFO] [...] [ros2_lf_binding]: Bound timer RID 0 (ActionServerNode::step_goals, period 100000000 ns)
[Bringup-1] [INFO] [...] [ros2_lf_binding]: Bound action server RID 1 (ActionServerNode::handle_goal, action 'analyze')
[Bringup-1] [INFO] [...] [ros2_lf_binding]: Bound action server RID 2 (ActionServerNode::get_result_callback, action 'analyze')
[Bringup-1] [INFO] [...] [ros2_lf_binding]: Bound action server RID 3 (ActionServerNode::handle_cancel, action 'analyze')
...
[Bringup-1] [INFO] [...] [action_example.action_client]: Feedback: samples_processed=0, progress=0.0%
...
[Bringup-1] [INFO] [...] [action_example.action_client]: Feedback: samples_processed=9, progress=90.0%
[Bringup-1] [INFO] [...] [action_example.action_server]: Goal succeeded
[Bringup-1] [INFO] [...] [action_example.action_client]: Result: success=true, results=[0, 1.1, 2.2, 3.3, 4.4, 5.5, 6.6, 7.7, 8.8, 9.9]
```

Both nodes run in one process here. The client's `rclcpp::shutdown()` after the result
therefore ends the whole program, and `ros2 lf launch` returns.

## Shutdown during a goal

End every active goal before the program shuts down. `rclcpp_action` throws when a
goal handle publishes feedback, reaches a final state or is destroyed while it is
still active after the shutdown. This server registers a pre-shutdown callback with
`Context::add_pre_shutdown_callback` that aborts every active goal, and its destructor
does the same.

The code is the same for stock ROS 2 and for rcllf. Under rcllf the callback runs as
part of the
[program's shutdown](../reference/ros2-lf-binding.md#action-server-pre-shutdown-callbacks),
so the client receives the abort result at a logical time.

## How the action maps to LF {#generated-lf-lfc-path}

An action has seven channels: goal, result and cancel requests, their three
responses, and feedback. Each channel is a port between the two reactors. ROS 2
carries the messages over DDS, and the port carries how many messages a callback sent:
a reaction that ran a sending callback writes that count on the port. The receiving
reaction takes exactly that many messages, and a message that does not arrive is
reported as lost.

The reactions of this example and the ports each can write:

| Reaction | Side | Trigger | Ports it can write |
|----------|------|---------|--------|
| `action_goal_send` | client | timer | `goal_req` |
| `action_goal_server` | server | `goal_req` | `goal_resp`, `feedback`, `result` |
| `action_result_server` | server | `result_req` | `result` |
| `action_cancel_server` | server | `cancel_req` | `cancel_resp`, `feedback`, `result` |
| step timer | server | timer | `feedback`, `result` |
| `action_shutdown` | server | `shutdown` | `feedback`, `result` |
| `action_goal_cb` | client | `goal_resp` | `goal_req`, `result_req`, `cancel_req` |
| `action_feedback` | client | `feedback` | `goal_req`, `result_req`, `cancel_req` |
| `action_result_cb` | client | `result` | `goal_req`, `result_req`, `cancel_req` |
| `action_cancel_cb` | client | `cancel_resp` | `goal_req`, `result_req`, `cancel_req` |

## Other launch files { #other-launch-files }

`colcon lf --package action_example` generates one program for each launch file of
the package:

| Launch file | What it runs |
|---|---|
| `cancel.launch.py` | a client that cancels its goal after the third feedback message |
| `chain.launch.py` | a result callback that sends a goal on a second action |
| `concurrent.launch.py` | a client that sends two goals in one timer tick, so two goals are active on the server at once |
| `dual.launch.py` | two action servers on one node, and a client with one goal for each |
| `action_server.launch.py` | the server alone, for a goal sent from outside the program with `ros2 action send_goal` |
| `action_client.launch.py` | the client alone |

## What to look at

- **The bound reactions.** The `Bound` lines list the callbacks. `action_goal_send` is
  the client's timer, which sends the goal. The three `action server` lines are the
  goal, result and cancel callbacks of the server.
- **What the analyzer read.** In `lf-analysis/action_example/bringup/system.json` the
  server node lists the action under `action_servers` and the client node under
  `action_clients`. The top-level `communication.actions` entry links the two and
  lists the goal, result and feedback fields.


## Next

- Next: [Lifecycle Nodes](lifecycle-example.md) adds a managed node that creates its
  timer when it is activated.
- Going deeper: [The Generated Program](../design/lf-generation.md#action-reactions)
  has the delays on the action ports and the limits of the mapping.
