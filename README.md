# rcllf

Deterministic ROS 2 nodes, coordinated by [Lingua Franca](https://www.lf-lang.org/).

rcllf reads a ROS 2 Jazzy C++ application, its node sources and its launch file, and
generates a Lingua Franca (LF) program that calls your existing callbacks in a fixed,
repeatable order. Your node code stays unchanged, and ROS 2 still carries the messages
over DDS.

This is a prototype release (v0.2.3).

## What rcllf makes repeatable

Under stock ROS 2 (the same nodes started with `ros2 launch` and the normal executor),
callbacks run in the order in which timer events and messages arrive, so two runs can
call them in a different order and with different messages. rcllf makes the order of
callbacks and the received messages repeatable, both in one process and when rcllf
splits the system into one process per node. The timing stays as it is under stock
ROS 2.

- **The order of callbacks.** rcllf gives every timer tick a logical time, the time at
  which the tick is due, computed from the timer's period instead of read from the
  clock. A message gets the logical time of the callback that published it. Callbacks
  run in the order of their logical times, and at one logical time a callback that
  receives a message runs after the callback that published it. Callbacks that
  exchange no messages can run at the same time on different threads.
- **The message a callback receives.** A subscriber's callback receives exactly the
  message that each publish produced, in every run, for a publish that meets two
  conditions:
    1. the publish is called from a timer callback or a subscription callback, and
    2. rcllf knows the largest number of messages that this callback publishes.

    rcllf reports such a message as missing when it does not arrive in time. A publish
    that fails either condition works as under stock ROS 2: the callback takes the
    message DDS has delivered by the time it runs.
    [Publication Correspondence](docs/guarantees/delivery.md) gives the details.
- **The timing stays as it is.** The wall-clock time at which a callback runs, and how
  long it takes, depend on the operating system, the CPU load and DDS.

[Time, Order and Guarantees](docs/guarantees/index.md#three-kinds-of-determinism)
states the exact conditions and limits of these three points, and the
[Support Matrix](docs/guarantees/support-matrix.md) lists the supported ROS 2 features.

These properties are checked by the generator, by every run of a generated program and by
repeated runs in CI. No formal proof exists.
[How the Guarantees Are Checked](docs/guarantees/evidence.md) names each check and the command
that repeats it.

## What is supported

- **ROS 2 Jazzy, C++ nodes (`rclcpp`)**, analyzed from source and a Python launch file.
- **Fast DDS (`rmw_fastrtps_cpp`)**, the RMW the dev container sets. A generated program with
  correspondence connections refuses to start under any other RMW.
- **One process**: every node of a launch file in one generated program.
- **One process per node** (`--federate per-node`): the same program split into
  federates that a Lingua Franca runtime coordinates.
- **One install path: Docker.** The dev container has ROS 2, the Lingua Franca
  compiler and every tool preinstalled. Tested on x86_64 Linux.

## Quick start

You need Git, [Docker](https://docs.docker.com/get-docker/) 20.10+ and
[Docker Compose](https://docs.docker.com/compose/install/) v2 or later.

```bash
git clone --branch v0.2.3 https://github.com/CPS-RWTH/rcllf.git
cd rcllf
git submodule update --init third_party/reactor-c
docker compose build dev
docker compose run --rm dev
```

The last command opens a shell in the dev container. On its first start it builds the
runtime and six of the eleven examples (the
[examples overview](docs/tutorials/index.md#running-examples) names them). In that shell, convert and run `pubsub_example`:

```bash
cd packages && source install/setup.bash
colcon lf --package pubsub_example && source install/setup.bash
ros2 lf launch pubsub_example bringup
```

Both nodes log from one process, `Bringup-1`, and every `Publishing:` line is followed
by an `I heard:` line with the same values.

- [Quickstart](docs/start/quickstart.md) shows this output next to a stock ROS 2
  run and has the commands to pull the release image instead of building it.
- [Your First LF Run](docs/tutorials/first-run.md) runs the steps Analyze,
  Configure, Generate, Build and Run one at a time and opens the files each step writes.

## Examples

Eleven example packages, each adding one ROS 2 construct to the ones before it:

| # | Example | ROS 2 construct |
|---|---|---|
| 1 | [`timer_example`](docs/tutorials/basics.md) | a wall timer |
| 2 | [`pubsub_example`](docs/tutorials/basics.md#pubsub_example) | a topic between two nodes |
| 3 | [`parameter_example`](docs/tutorials/basics.md#parameter_example) | a parameter file in the launch file |
| 4 | [`service_example`](docs/tutorials/services-and-actions.md) | a service with a client and a server |
| 5 | [`action_example`](docs/tutorials/services-and-actions.md#action_example) | an action with goal, feedback and result |
| 6 | [`lifecycle_example`](docs/tutorials/node-structure.md) | a managed lifecycle node |
| 7 | [`component_example`](docs/tutorials/node-structure.md#component_example) | a composable node |
| 8 | [`callback_group_example`](docs/tutorials/node-structure.md#callback_group_example) | MutuallyExclusive and Reentrant callback groups |
| 9 | [`fusion_example`](docs/tutorials/sensor-fusion.md) | two `message_filters` synchronizers |
| 10 | [`system_bringup`](docs/tutorials/full-systems.md) | a launch file that includes other packages |
| 11 | [`brake_fusion`](docs/tutorials/full-systems.md#brake_fusion) | eight nodes braking a simulated vehicle (MuJoCo) to a repeatable stop |

[Run rcllf on Your Workspace](docs/guides/run-on-your-workspace.md) converts your own
package.

## Repository layout

| Path | Contents |
|---|---|
| [`tools/colcon_lf/`](tools/colcon_lf/README.md) | The converter: `colcon lf-analyze`, `lf-generate`, `lf-build` and `colcon lf`. |
| `tools/ros2lf/` | The `ros2 lf` commands that list and launch generated programs. |
| [`tools/lf_eval/`](tools/lf_eval/README.md) | Trace analysis (`lf-eval`, experimental). |
| [`packages/lf-frame/`](packages/lf-frame/README.md) | The runtime that generated programs link: the binding between Lingua Franca and `rclcpp`, its messages, and the rcllf variants of `message_filters`, `tf2` and the plant interface. |
| [`packages/src/`](packages/README.md) | The eleven examples, the showcases, and test fixtures (`*_fixture` and `fixtures/`). |
| `docker/`, `docker-compose.yml` | The container image and its services. |
| `third_party/` | The Lingua Franca C runtime (`reactor-c`, a submodule) and the patches rcllf applies to it. |
| [`scripts/`](scripts/README.md) | Lint, format and the checks CI runs. |
| `docs/`, `mkdocs.yml` | The source of the documentation site. |

`packages/` is the colcon workspace. The converter writes `packages/lf-analysis/` and
`packages/lf-generated/`; neither is in the repository.
[Code Structure](docs/internals/code-structure.md) lists the modules inside each tool.

## Experimental

These parts ship, but are outside the supported scope above:

- Per-process federation, a custom federation YAML, and federation across hosts.
- Decentralized coordination (`--coordination decentralized`).
- rcllf variants of `message_filters` (BNA synchronizer) and `tf2`.
- Tracing and trace analysis (`docker/trace.sh`, `lf-eval`, `ros2 lf eval`, `ros2 lf report`).
- The soundness check (the `soundness-check` Compose service) and the resolved-model reports.
- The plant replay (`RCLLF_PLANT_REPLAY`). MuJoCo is the only plant that ships.
- arm64 / NVIDIA Jetson boards.
- The packages in `packages/src/` other than the eleven examples (test fixtures and showcases).

## Documentation

The documentation is at <https://cps-rwth.github.io/rcllf/>. To build it locally with
MkDocs:

```bash
docker compose up docs   # http://127.0.0.1:8000
```

Without Docker, in a Python 3 virtual environment (Ubuntu 24.04 and other current
distributions refuse a system-wide `pip install`):

```bash
python3 -m venv .venv && . .venv/bin/activate
pip install -r requirements-docs.txt && mkdocs serve
```

`NO_MKDOCS_2_WARNING=1` hides the notice about MkDocs 2.0 that mkdocs-material prints at
startup. The pinned mkdocs-material requires `mkdocs<2`.

## Contributing, citing, license

See [CONTRIBUTING.md](CONTRIBUTING.md). The method is described in
[arXiv:2606.09203](https://doi.org/10.48550/arXiv.2606.09203). If you use rcllf in
academic work, cite that paper; [CITATION.cff](CITATION.cff) has the entry.
Apache-2.0, see [LICENSE](LICENSE).
