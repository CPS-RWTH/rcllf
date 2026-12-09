# tools/: the command line tools

| Tool | Commands | Contents |
|---|---|---|
| [`colcon_lf/`](colcon_lf/README.md) | `colcon lf-analyze`, `colcon lf-generate`, `colcon lf-build`, `colcon lf` | The converter. It reads the node sources and the launch file, writes the extracted model, and generates and builds the Lingua Franca program. |
| `ros2lf/` | `ros2 lf list`, `ros2 lf launch`, `ros2 lf scan`, `ros2 lf eval`, `ros2 lf report` | Lists and starts generated programs, and lists what a workspace contains. `eval` and `report` call `lf_eval`. |
| [`lf_eval/`](lf_eval/README.md) | `lf-eval` | Trace analysis (experimental). |

Each tool is a Python package with its own `pyproject.toml` and its own tests. The
container installs all three when it starts.

[Command Line](../docs/reference/cli.md) lists every command and flag.
