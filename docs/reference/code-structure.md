# Code Structure

rcllf's runtime packages live under `packages/`, its Python tools under `tools/`, the LF
runtime under `third_party/reactor-c`, and the build and CI files under `docker/`,
`scripts/` and `.github/workflows/`. [Architecture](../design/architecture.md) explains how
the parts work together.

## Runtime packages (`packages/`)

`packages/` is the colcon workspace root. `packages/src/` holds the application
packages (`pubsub_example`, `component_example`, `system_bringup` and similar). They are
ordinary ROS 2 packages that the analyzer reads and the generator converts.

`packages/lf-frame/ros2_lf_binding/` is the [binding](ros2-lf-binding.md): the C++ library
through which the reactions of the generated program call the callbacks of your nodes. Its
key files:

| File | Role |
|---|---|
| `include/ros2_lf_binding/ros2_lf_binding.h` | Public API |
| `include/ros2_lf_binding/node_registry.h` | Node registration interface |
| `src/runtime.cpp` | Runtime lifecycle |
| `src/node_binding.cpp` | Node-to-reactor binding |
| `src/reaction_dispatch.cpp` | Reaction dispatch into ROS 2 callbacks |

The other packages under `packages/lf-frame/`:

| Package | Contents |
|---|---|
| `ros2_lf_msgs` | The interfaces the binding uses internally |
| `rcllf_plant` | The simulation plants ([Plants](../features/plants.md)), among them the MuJoCo vehicle that `brake_fusion` drives |
| `rcllf_message_filters` | The [BNA synchronizer](../features/bna-synchronizer.md), experimental |
| `rcllf_tf2` | [tf2](../features/tf2.md), experimental |

`packages/lf-analysis/` and `packages/lf-generated/` hold the output of
`colcon lf-analyze` and `colcon lf-generate`: the `system.json` files and the generated
`.lf` programs and packages. Both are gitignored, and the pipeline recreates them.

### Plant test builds { #plant-test-builds }

`rcllf_plant` builds a second library, `rcllf_plant_fault`, only when `BUILD_TESTING`
is on. It is the Transactor, the library that steps the simulator, compiled with a
fault hook. The hook reads `RCLLF_PLANT_FAULT`:

- `hang:<k>` blocks plant step k forever;
- `delay:<k>:<ms>` makes plant step k return late.

Only test executables link `rcllf_plant_fault`, and the production library `rcllf_plant`
refuses to start when `RCLLF_PLANT_FAULT` is set. `brake_fusion`'s
`test/test_plant_timeout.py` runs the simulator on that build and checks the result from
outside the process: `plant_timeout` is logged for step k, no state is published for step
k or later, and the exit code is 3.

## Tooling (`tools/`)

| Directory | What it does | Docs |
|---|---|---|
| `tools/colcon_lf/` | The `colcon lf-analyze`, `lf-configure`, `lf-generate`, `lf-build` and `lf` verbs. Its [README](https://github.com/CPS-RWTH/rcllf/blob/main/tools/colcon_lf/README.md) maps the modules and the tests | [CLI](cli.md), [What the Analyzer Reads](../design/extraction.md), [The Generated Program](../design/lf-generation.md) |
| `tools/lf_eval/` | Trace evaluation: reads LTTng traces and computes timing metrics | [Tracing](../features/tracing.md) |
| `tools/ros2lf/` | The `ros2 lf` command extension (`list`, `launch`, `scan`, `eval` and `report` verbs) | [CLI](cli.md) |

The benchmark orchestrator is kept outside rcllf and computes its trace metrics with
`tools/lf_eval/`. The rcllf paper,
[arXiv:2606.09203](https://doi.org/10.48550/arXiv.2606.09203), describes the method and
the results.

### Module layout { #module-layout }

All paths are under `tools/colcon_lf/colcon_lf/`.

**The analyzer** (`colcon lf-analyze`). Three parsers read the launch files, the C++
sources and the `CMakeLists.txt` files. `comm_analysis/` joins their results into the
topics, services and actions between the nodes, and `graph/` builds the `SystemGraph`
that becomes `system.json` ([`system.json` reference](data-model.md)):

```text
Launch files (.py/.xml/.yaml)   C++ source (.cpp/.hpp)     CMakeLists.txt
       |                           |                          |
  launch_analysis/            node_analysis/            node_analysis/
    parser.py                  clang_parser.py           cmake_parser.py
       |                           |                          |
       v                           v                          v
  LaunchGraph               NodeInfo (per node)          CMakeInfo
       |                           |                          |
       +---------------------------+--------------------------+
                                   |
                            comm_analysis/
                             topic_mapper.py
                                   |
                                   v
                          SystemCommunication
                                   |
                                graph/
                            hierarchical.py
                                   |
                                   v
                             SystemGraph
                              /        \
                        output/       visualization/
                       JSON files     SVG and PDF graphs
```

**The generator** (`colcon lf-generate`). Generation runs in three stages:

1. `generation/lf_generator.py` converts the `SystemGraph` into an intermediate LF
   model, defined in `generation/lf_model.py`.
2. `generation/lf_emitter.py` writes that model as `.lf` text.
3. `verb/generate.py` is the command. It finds the `system.json` files and runs the two
   stages above.

`generation/lf_naming.py` holds the naming rules. The other directories:

| Directory | Contents |
|---|---|
| `exec_config/` | Reads, checks and resolves `execution.yaml` |
| `resolved_model/` | Builds and checks `resolved_model.json` ([Resolved Configuration Model](resolved-model.md)) |
| `features/` | The hazard checks, the diagnostic codes and the generator of the [Support Matrix](../features/support-matrix.md) |
| `federation/` | Splits a system into federates and writes the federation files ([Federation](../features/federation.md)) |
| `verb/` | One module per `colcon` verb |

### Installing `lf-eval` { #install-lf-eval }

In the dev container `lf-eval` is on the `PATH`. Outside it, install the Python package
`tools/lf_eval`, which sits outside the colcon workspace, with pip:

```bash
pip install -e "tools/lf_eval[test]"
```

`tools/lf_eval/pyproject.toml` defines two extras:

| Extra | Adds | Needed for |
|---|---|---|
| `test` | `pytest`, `pytest-cov` | running the test suite of `tools/lf_eval` |
| `stats` | `scipy` | the KS-test consistency check of the `determinism` metric. Without it, the metric uses a NumPy statistic and reports the p-value as `NaN` |

pip always installs the runtime dependencies `matplotlib`, `numpy` and `pyyaml`. The trace
files are read through a system package. `lf-eval` uses the first of these readers it finds,
or the one `--backend {bt2,cli}` names:

- `bt2`: the Python bindings of the system package `python3-bt2`, which the tracing
  Docker images contain;
- `cli`: the `babeltrace2` or `babeltrace` (v1) command, whose text output it parses.

## Runtime dependency

`third_party/reactor-c` is a git submodule pinned to one commit. It is the Lingua Franca
C runtime that the generated program links against. The submodule stays at the upstream
commit; the image build applies the patches in `third_party/patches/` to its copy.

## Infrastructure

| Directory | Contents |
|---|---|
| `docker/` | The layered Dockerfile (`base` / `tracing` / `dev` / `deps` / `lf-rti` targets), the container entrypoint, and `trace.sh` for LTTng session setup |
| `scripts/` | The lint, format and visualization helpers, the documentation checks, and the fresh-clone gate (`fresh_clone_gate.sh`) |
| `scripts/ci/` | The steps the CI jobs run |
| `.github/workflows/` | The CI, docs and Docker-image jobs described in `CONTRIBUTING.md` |

