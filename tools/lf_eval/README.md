# lf_eval

Trace analysis for rcllf: reads LTTng traces and computes latency, CPU,
determinism and chain metrics. Entry points are the `lf-eval` command (also `python -m lf_eval`) and the
`ros2 lf eval` and `ros2 lf report` verbs.

Some modules (`chain_latency`, `results_report`) serve
the benchmark orchestrator that lives in the development repository. They work
on any run directory with the documented layout. Their tests read recorded
fixtures of that orchestrator and stay in the development repository with them.
