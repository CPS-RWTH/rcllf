# Closed Loop with a Simulator

`brake_fusion` is an emergency-braking system of eight nodes that brakes a simulated
vehicle in front of an obstacle. The node code is the same under stock ROS 2 and under
rcllf. Under stock ROS 2 the vehicle stops at a different position from run to run.
Under rcllf it stops at the same position in every run.

## Scenario

A vehicle drives at 15 m/s towards an obstacle 40 m ahead. Full braking slows it by
8 m/s^2. The vehicle is a plant: a simulated physical system that the program runs in
a closed loop. Here the plant is a MuJoCo model that the `simulator` node advances in
steps of 1 ms.

- `simulator` steps the plant, publishes `/sim/state` and applies `/brake_cmd`
- `radar` and `radar2` (every 20 ms; `radar2` reads 0.5 m long) and `camera`
  (every 30 ms) measure the range; `wheel_speed` (every 10 ms) the speed
- `radar_tracker` smooths both radar streams into `/radar/track`
- `fusion` pairs radar track and camera messages with a `message_filters`
  ApproximateTime synchronizer and publishes the mean range
- `controller` (every 25 ms) computes the time to collision and commands a
  partial brake below 2.45 s and a full brake below 1.141 s

<a id="communication"></a>

```text
simulator --/sim/state--> radar, radar2, camera, wheel_speed
radar, radar2 --/radar/range--> radar_tracker --/radar/track--> fusion
camera --/camera/range--> fusion --/fused/range--> controller
wheel_speed --/wheel/speed--> controller --/brake_cmd--> simulator
```

## What the comparison shows

| | Stock ROS 2 (`t2_separate.launch.py`) | rcllf (`t2_approx.launch.py`) |
|---|---|---|
| Processes | one per node | one generated program |
| Message stamps | wall-clock time | logical time |
| Order of the two radars, pairs formed, input of each controller tick | depend on scheduling and on the time DDS takes | fixed by logical time |
| Stopping position | between 34.64 m and 36.49 m, differs from run to run | between 34.64 m and 36.49 m, the same in every run |

Every run must stop between 34.64 m and 36.49 m. This band follows from the vehicle
and controller parameters and from the sensing errors the controller is designed for.

## Run

The first start of the dev container builds `brake_fusion`. Run the two versions
inside the dev container from `packages/`, one after the other:

<div class="rlf-snippet-grid" markdown>

<div markdown>

**Stock ROS 2** (one process per node)

```bash
source install/setup.bash
FASTDDS_BUILTIN_TRANSPORTS=UDPv4 \
  ros2 launch brake_fusion t2_separate.launch.py
```

</div>

<div markdown>

**rcllf** (one generated LF program)

```bash
source install/setup.bash
colcon lf-analyze --package brake_fusion
colcon lf-generate \
  --system-json lf-analysis/brake_fusion/t2_approx/system.json \
  --exec-config src/brake_fusion/config/t2/subs.execution.yaml
colcon build --packages-select lf_generated_brake_fusion_t2approx
source install/setup.bash
FASTDDS_BUILTIN_TRANSPORTS=UDPv4 \
  ros2 launch lf_generated_brake_fusion_t2approx lf_t2approx.launch.py
```

</div>

</div>

`brake_fusion` has 22 launch files and several execution configs, all described in
its README (`packages/src/brake_fusion/README.md`). The rcllf commands convert one
launch file, so they run the steps one at a time. `--exec-config` names the execution
config of this comparison. It requires that all eleven topics between the nodes are
admitted edges, and it sets how long each subscription waits for its message.

To run both versions at the same time, give each shell its own `ROS_DOMAIN_ID`. The
two simulators then do not receive each other's messages.

The Generate step prints three `[INFO]` lines:

```text
    ! [INFO] RCLLF-H001 subscription '/brake_cmd' on node 'simulator': best_effort QoS reliability on admitted correspondence edge(s) /brake_cmd (controller -> simulator). Drops become missing outcomes, see the deadline hook (the subscription's requested-deadline-missed callback).
    ! [INFO] RCLLF-H001 subscription '/radar/range' on node 'radar_tracker': best_effort QoS reliability on admitted correspondence edge(s) /radar/range (radar -> radar_tracker), /radar/range (radar2 -> radar_tracker). Drops become missing outcomes, see the deadline hook (the subscription's requested-deadline-missed callback).
    ! [INFO] RCLLF-H001 subscription '/radar/track' on node 'fusion': best_effort QoS reliability on admitted correspondence edge(s) /radar/track (radar_tracker -> fusion). Drops become missing outcomes, see the deadline hook (the subscription's requested-deadline-missed callback).
```

[RCLLF-H001](../reference/diagnostic-codes.md#rcllf-h001) says that these topics use
best-effort QoS. DDS may drop a message on such a topic, and rcllf then reports the
message as missing.

## Compare the stops

Each run prints one line when the vehicle stands still. It then keeps running until
you stop it with Ctrl-C:

```text
BF_STOP position=<m> step=<ms>
```

Three stock runs gave three positions:

```text
BF_STOP position=35.459722000004575 step=3715
BF_STOP position=35.428510080004621 step=3727
BF_STOP position=35.542836000004669 step=3770
```

Every run under rcllf gives the same line:

```text
BF_STOP position=35.369890000004609 step=3742
```

## When the run under rcllf ends early { #when-the-run-ends-early }

The generated program checks that it keeps up with the wall clock. When it falls more
than 200 ms behind, it logs
[`worker_lag_exceeded`](../reference/troubleshooting.md#worker-lag-exceeded) and ends
with exit code 3. Leave such a run out of the comparison and run again.

## Next

Choose by what you want to do next:

- **"I want to run my own system."**
  [Run rcllf on Your Workspace](../guides/bring-your-own-code.md) starts the Convert
  Your System tab. It takes a package or a workspace of yours through the steps.
- **"I want to see what else rcllf can do."** The
  [Features overview](../features/index.md) lists every feature with its page.
- **"I want to build a closed loop like this one."**
  [Simulated Plants](../features/plants.md) describes how a simulator runs inside
  the generated program.
