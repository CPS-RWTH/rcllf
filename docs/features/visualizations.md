# Visualizations

`colcon lf-analyze` draws the system it extracted as Graphviz graphs. This page
generates them and describes each graph. All graphs are rendered from the extracted
`system.json`, the model the generator converts. Check them for the nodes, topics and
callbacks you expect before you generate code.

## Generating visualizations

```bash
docker compose run --rm dev colcon lf-analyze --package pubsub_example
```

One run analyses every launch file of the package (four for `pubsub_example`) and
writes each result to `packages/lf-analysis/<package>/<launch-stem>/`. The graphs
are in the `viz/` folder there, for example
`packages/lf-analysis/pubsub_example/bringup/viz/system_graph.svg`. Open the SVG
files in a browser.

For `pubsub_example/bringup`, the default writes:

```text
viz/launch_graph.svg
viz/comm_graph.svg
viz/system_graph.svg
viz/topology.svg
viz/nodes/publisher_node_internals.svg
viz/nodes/subscriber_node_internals.svg
```

`--format` selects what is written:

| Option | Writes |
|---|---|
| `--format all` (the default) | the JSON model and SVG graphs |
| `--format svg` | the JSON model and SVG graphs |
| `--format pdf` | the JSON model and PDF graphs (`viz/topology.svg` and `launch/launch_graph.svg` stay SVG) |
| `--format json` | the JSON model only, no `viz/` folder |

`--viz-only` redraws the graphs from an existing `system.json` without extracting
again.

The `dot` binary of the `graphviz` package draws the graphs. It is installed in the
container. Outside the container, install it with `sudo apt install graphviz`
(Ubuntu/Debian) or `brew install graphviz` (macOS).

## Launch graph

**File:** `viz/launch_graph.svg` (also written to `launch/launch_graph.svg`)

The launch file include hierarchy: what the launch file starts and how it is
organized.

- **Blue boxes:** launch files (package and file name)
- **Yellow ellipses:** ROS 2 nodes (package and node name)
- **Dashed boxes:** group actions with a namespace
- **Edges:** include relationships

## Node internals

**Files:** `viz/nodes/<node_name>_internals.svg`

One node's internal structure: what triggers what.

- **Diamonds:** triggers (timers, subscriptions, service servers, action servers)
  with callback group annotations. Service servers are pink.
- **Green boxes:** callbacks with parameter signatures
- **Salmon boxes:** publishers
- **Pink boxes:** service clients
- **Purple boxes:** action clients
- **Gray text:** member variables with read and write edges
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

All layers of the full system in one view.

- **Blue cluster borders:** launch file scopes
- **Dashed gray clusters:** namespace groups
- **Yellow record boxes:** nodes with a summary (timer count, pub/sub topics, services)
- **Inter-node edges:** the same as the communication graph

## Topology

**File:** `viz/topology.svg`

The system drawn in the style of an LF program: one box per node with its ports and
reactions, and wires for the topics between them. It is always written as SVG. Its
layout suits linear pipelines. On systems with many fan-in and fan-out edges the wires
can overlap, so use the system graph there.

## Limits

Remappings, launch arguments and composable-container membership are in `system.json`
but are not drawn.
