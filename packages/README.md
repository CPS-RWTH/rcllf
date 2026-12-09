# packages/: the colcon workspace

`packages/` is the workspace root: run `colcon build` and `colcon lf` from here.

| Path | Contents |
|---|---|
| [`lf-frame/`](lf-frame/README.md) | The runtime packages that every generated program links. |
| `src/` | Application packages: the eleven [examples](../docs/tutorials/index.md), the showcases, and test fixtures. |
| `src/*_fixture/`, [`src/fixtures/`](src/fixtures/README.md) | Test fixtures. The tests and CI load them. They are not examples. |

The converter writes two more folders here. Neither is in the repository.

| Path | Written by | Contents |
|---|---|---|
| `lf-analysis/` | `colcon lf-analyze` | The extracted model of each package (`system.json`) and its diagrams. |
| `lf-generated/` | `colcon lf-generate` | One package `lf_generated_<name>` per converted launch file. |

`build/`, `install/` and `log/` are the usual colcon output.

Your own packages go into `src/`.
[Run rcllf on Your Workspace](../docs/guides/run-on-your-workspace.md) has the steps.
