# lf_eval test fixtures: provenance

Every fixture listed here was cut from a real run's LTTng trace. None holds a
message payload: the events keep only trace event names, timestamps, process and thread ids, CPU numbers,
handle and pointer values, queue depths and QoS settings, and topic, node and
callback names. Tests read them and never change them.

| Fixture | Source run | What it keeps | Used by |
|---|---|---|---|
| `rslcpp_intra_648.json` | `20261010T113448Z_rslcpp_default_r1` of campaign `w6f-full/rq4-sentry-pipeline_20261010T111651Z`: rcllf's own `sentry_pipeline` nodes under the rslcpp executor ([TUMFTM/rslcpp](https://github.com/TUMFTM/rslcpp), Apache-2.0) | 396 events in a window with 6 sink callbacks (`provenance.window_ns`), plus the analyzed `system` description of the pipeline | `test_chain_latency.py` |

`rslcpp_intra_648.json` was cut by a one-off script that is not kept; its
`provenance` block names the run and the window.

The source runs themselves are not part of the repository.
