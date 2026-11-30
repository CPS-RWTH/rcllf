# Code Structure

Where each part of rcllf lives in the repository.

## Runtime packages (`packages/`)

`packages/` is the colcon workspace root. `packages/src/` holds the application
packages (`pubsub_example`, `component_example`, `system_bringup` and similar):
ordinary ROS 2 packages that the extraction tool reads and the generator targets.

`packages/lf-frame/ros2_lf_binding/` is the LF runtime binding, the C++ layer
that lets a Lingua Franca federate host ROS 2 node code. Key files:

| File | Role |
|---|---|
| `include/ros2_lf_binding/ros2_lf_binding.h` | Public API |
| `include/ros2_lf_binding/node_registry.h` | Node registration interface |
| `src/runtime.cpp` | Runtime lifecycle |
| `src/node_binding.cpp` | Node-to-reactor binding |
| `src/reaction_dispatch.cpp` | Reaction dispatch into ROS 2 callbacks |

[Architecture](../design/architecture.md) shows how the binding fits the
pipeline, and [Binding Internals](ros2-lf-binding.md) describes the API.

The other packages next to the binding:

| Package | Contents |
|---|---|
| `packages/lf-frame/ros2_lf_msgs/` | The interfaces the binding uses internally |
| `rcllf_plant` | The simulation plants ([Plants](../features/plants.md)), among them the MuJoCo vehicle that `brake_fusion` drives |
| `rcllf_message_filters` | The [BNA synchronizer](../features/bna-synchronizer.md), experimental |
| `rcllf_tf2` | [tf2](../features/tf2.md), experimental |

`packages/lf-analysis/` and `packages/lf-generated/` hold the output of
`colcon lf-analyze` and `colcon lf-generate`: the extracted `system.json` graphs
and the emitted `.lf` and launch files. Both are gitignored, and the pipeline
recreates them.

## Tooling (`tools/`)

| Directory | What it does | Docs |
|---|---|---|
| `tools/colcon_lf/` | Extraction and generation CLI (`colcon lf-analyze / lf-generate / lf-build / lf`). Its [README](https://github.com/CPS-RWTH/rcllf/blob/main/tools/colcon_lf/README.md) maps the modules and the tests. | [CLI](cli.md), [Extraction](../design/extraction.md), [LF Code Generation](../design/lf-generation.md) |
| `tools/lf_eval/` | Trace evaluation: reads LTTng/CTF traces and computes timing metrics. | [Tracing](../features/tracing.md) |
| `tools/ros2lf/` | The `ros2 lf` command extension (`list`, `launch`, `scan`, `eval` and `report` verbs). | [CLI](cli.md) |

The benchmark orchestrator is not part of this repository. The method and the results are in the rcllf paper,
[arXiv:2606.09203](https://doi.org/10.48550/arXiv.2606.09203), and the trace metrics it uses are computed by `tools/lf_eval/`.

## Runtime dependency

`third_party/reactor-c` is a git submodule pinned to one commit: the Lingua
Franca C runtime that generated code links against. The image build applies the
patches in `third_party/patches/` to it. The submodule itself stays unmodified.

## Infrastructure

| Directory | Contents |
|---|---|
| `docker/` | The layered Dockerfile (`base` / `tracing` / `dev` / `deps` / `lf-rti` targets), the container entrypoint, and `trace.sh` for LTTng session setup |
| `scripts/` | The lint, format and visualization helpers, the documentation checks, and the fresh-clone gate (`fresh_clone_gate.sh`) |
| `scripts/ci/` | The steps the CI jobs run |
| `.github/workflows/` | The CI, docs and Docker-image jobs described in `CONTRIBUTING.md` |

