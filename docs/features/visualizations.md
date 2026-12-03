# System Graphs

`colcon lf-analyze` draws the system it read as Graphviz graphs. All graphs are drawn
from the analyzer's `system.json`, the model that the generator converts. Check them
for the nodes, topics and callbacks you expect before you generate code.

## Draw the graphs

`colcon lf` analyzes with `--format json`, which writes the model and
`launch/launch_graph.svg` only. The graphs come from `colcon lf-analyze` run on its
own:

```bash
docker compose run --rm dev colcon lf-analyze --package pubsub_example
```

One run analyzes every launch file of the package (four for `pubsub_example`) and
writes each result to `packages/lf-analysis/<package>/<launch-stem>/`. The graphs are
in the `viz/` folder there, for example
`packages/lf-analysis/pubsub_example/bringup/viz/system_graph.svg`. Open the SVG files
in a browser.

For `pubsub_example/bringup`, the default writes:

```text
viz/comm_graph.pdf
viz/comm_graph.svg
viz/launch_graph.pdf
viz/launch_graph.svg
viz/nodes/publisher_node_internals.pdf
viz/nodes/publisher_node_internals.svg
viz/nodes/subscriber_node_internals.pdf
viz/nodes/subscriber_node_internals.svg
viz/system_graph.pdf
viz/system_graph.svg
viz/topology.svg
```

`--format` selects what is written:

| Option | Writes |
|---|---|
| `--format all` (the default) | the JSON model, SVG graphs and a PDF of each graph except `viz/topology.svg` |
| `--format svg` | the JSON model and SVG graphs |
| `--format pdf` | the JSON model and PDF graphs (`viz/topology.svg` and `launch/launch_graph.svg` stay SVG) |
| `--format json` | the JSON model only, no `viz/` folder |

`--viz-only` redraws the graphs from an existing `system.json` without analyzing
again. The `dot` program of the `graphviz` package draws the graphs; the dev container
has it.

`scripts/reviz.py path/to/system.json` redraws the graphs on a host without Docker or
ROS 2. It needs Python and `dot` on the host (`sudo apt install graphviz` on
Ubuntu/Debian, `brew install graphviz` on macOS).

## Launch graph

**File:** `viz/launch_graph.svg` (also written to `launch/launch_graph.svg`)

What the launch file starts and how it is organized: its include hierarchy.

- **Blue boxes:** launch files (package and file name)
- **Yellow ellipses:** ROS 2 nodes (package and node name)
- **Dashed boxes:** group actions with a namespace
- **Edges:** include relationships

## Node internals

**Files:** `viz/nodes/<node_name>_internals.svg`

One node's internal structure: what triggers what.

- **Diamonds:** triggers (timers, subscriptions, service servers, action servers),
  with their callback groups. Service servers are pink.
- **Green boxes:** callbacks with their parameters
- **Salmon boxes:** publishers
- **Pink boxes:** service clients
- **Purple boxes:** action clients
- **Gray text:** member variables, with edges for reads and writes
- **Yellow note:** declared parameters with types and defaults
- **Edges:** trigger to callback, callback to publisher, callback to variable

## Communication graph

**File:** `viz/comm_graph.svg`

The communication between nodes.

- **Blue boxes:** nodes
- **Solid black edges:** topic connections, labeled with topic name and message type
- **Dashed blue edges:** service connections (client to server)
- **Bold purple edges:** action connections (client to server)

## System graph

**File:** `viz/system_graph.svg`

All layers of the system in one view.

- **Blue cluster borders:** launch file scopes
- **Dashed gray clusters:** namespace groups
- **Yellow record boxes:** nodes with a summary (timer count, topics, services)
- **Edges between nodes:** the same as in the communication graph

## LF-style diagram { #topology }

**File:** `viz/topology.svg`

The system drawn in the style of an LF program: one box per node with its ports and
reactions, and wires for the topics between them. It is always written as SVG. Its
layout suits linear pipelines. On systems with many fan-in and fan-out edges the wires
can overlap; use the system graph there.

## Limits

Remappings, launch arguments and composable-container membership are in `system.json`
but are not drawn.

## Next steps

- [Record and Analyze a Trace](tracing.md): measure what the running program did.
- [system.json](../reference/data-model.md): every field the graphs are drawn from.
