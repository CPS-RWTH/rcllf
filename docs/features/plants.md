# Simulated Plants

A *plant* is a simulated physical system that a node of the program steps in a closed
loop. The `rcllf_plant` package makes such a loop comparable across runs: the plant
advances only when its node asks for exactly one step, and every step leaves one log
line with a hash of the full plant state. Two runs with the same inputs can therefore
be compared step by step from their logs. The node keeps its own logic and its own
clock.

## Read a plant's log

`brake_fusion` is the shipped package with a plant: a MuJoCo vehicle that brakes toward
a stop, driven by a fusion pipeline. [Example 11](../examples/brake-fusion.md) compares
a stock ROS 2 run of it with an rcllf run. Both runs write the plant log in the same
form. `simulator_node` writes it into the directory named by `BF_LOG_DIR`, and writes
no file when the variable is unset. The stock launch needs no generation step:

```bash
docker compose run --rm dev bash -c \
  'FASTDDS_BUILTIN_TRANSPORTS=UDPv4 BF_LOG_DIR=/tmp/bf ros2 launch brake_fusion t2_separate.launch.py'
```

Wait for the stop line, then press Ctrl-C:

```text
[simulator_node-1] [INFO] [1795772470.794285017] [simulator]: BF_STOP position=35.426706000004508 step=3705
```

`/tmp/bf` then holds `simulator.jsonl`, the plant log, and one `.jsonl` file per node.
To compare two runs, compare the `state_hash` of the same `step` in the two
`simulator.jsonl` files. Under stock ROS 2 the stop line can differ from run to run;
under rcllf it is the same in every run.

The plant log has one `plant` line at the start and one `plant_step` line per step. Each line starts with `gs`, a sequence number, and
`wall_ns`, the wall-clock time of the line:

```json
{"gs":0,"wall_ns":1795772496242489322,"ev":"plant","plant":"mujoco","mujoco_version":"3.14.0","timestep":0.001,"episode":1,"seed":0,"plant_step_timeout_ms":1000,"fault":"","state_hash":"886aa3b9613e7d2b","status":"OK"}
{"gs":2,"wall_ns":1795772496248048455,"ev":"plant_step","step":1,"state_hash":"d8e3366ae9f05787","output_hash":"d8e3366ae9f05787","backend_steps":1,"clock_drift_ns":0,"plant_wall_ns":69049}
```

The state hash covers MuJoCo's positions and velocities (`qpos` and `qvel`). The output
hash covers what the step returned.

The simulator takes these parameters:

| Parameter | Default | Meaning |
|---|---|---|
| `plant` / `$BF_PLANT` | `mujoco` | Only `mujoco` is accepted. Any other value stops the node at start. |
| `plant_step_timeout_ms` | `1000` | The step timeout. A step that takes longer ends the run. |
| `plant_seed` | `0` | The episode seed, logged in the `plant` line. |

## Write a node that drives a plant

`rcllf_plant` has three parts:

| Part | What it does |
|---|---|
| `rcllf_plant::PlantAdapter` | The interface a simulator backend implements: `describe()`, `reset()`, `step()`, `probe()`. A backend is constructed paused. |
| `rcllf_plant::Transactor` | The only caller of a backend. It runs the backend on its own plant thread and checks every request and every result. |
| `rcllf_plant::MujocoBackend` | MuJoCo 3.14.0 with the `brake_fusion` vehicle: one body on a slide joint, 1 ms step. |

A node that drives a plant does three things:

1. It creates a `Transactor` around a backend.
2. It calls `reset()` once with an episode number, an explicit seed and the initial
   state.
3. It calls `step()` once per step with `step_id` = previous + 1 and
   `logical_ns` = `step_id × step_ns`.

`reset()` refuses a reset without a seed. It also refuses an initial state with a value
that is not finite or that lies below the backend's `Descriptor::state_min`. The
refusal is an `std::invalid_argument` that names the value, and the Transactor stays
usable.

The Transactor answers each step with one of these statuses:

| Status | When |
|---|---|
| `OK` | The backend advanced exactly one step. |
| `STALE` | The request is refused before the backend is touched: a wrong episode, a different `step_ns`, a skipped or repeated `step_id`, a `logical_ns` off the step grid, or input channels that do not match the backend's description. |
| `MISMATCH` | The backend's step counter is not `step_id`, or its own clock is more than half a step from `logical_ns`. |
| `TIMEOUT` | The step did not finish within `plant_step_timeout_ms`. |
| `BACKEND_FAULT` | The backend threw an exception. |

After any status other than `OK` and `STALE`, the Transactor is closed and touches the
backend no more. A node publishes nothing from such a step. `brake_fusion`'s simulator
then logs `plant_timeout` or `plant_fault` and ends with `std::quick_exit(3)`, which
skips the destructors: a destructor would wait for a plant thread that may never
return.

The tolerance of half a step is the largest that still tells one step from zero steps
or two. It absorbs the rounding of a simulator clock in floating point. For MuJoCo's
`data->time` that rounding stays far below a nanosecond per step.

## Next steps

- [Record and replay](external-topics.md#record-and-replay): record the stamped
  messages that entered a run and feed them to the program again.
- [System Graphs](visualizations.md): draw the system that drives the plant.
