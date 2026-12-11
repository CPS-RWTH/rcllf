# Semantic trace goldens

Recorded from real traced runs of the generated `correspondence_fixture`
(`corr_bringup`), never hand-written. Capture, inside the dev container after
`colcon build` and
`LF_EXEC_CONFIG=$PWD/tools/colcon_lf/tests/runtime/corr_many_execution.yaml bash docker/lf_build.sh correspondence_fixture`
(the edges need a declared burst bound to be admitted):

    RCLLF_REQUIRE_RUNTIME_SMOKE=1 bash scripts/record_semantic_golden.sh

Each directory holds `semantic_events.jsonl` (the rcllf events of the recorded
CTF, dumped by `lf_eval.semantic.reader.dump_jsonl`, first line the reader
stats), the run manifest `trace_manifest.json` and the static manifest
`rcllf_trace_manifest.json`. The CTF itself is not kept.

| Directory | Run |
|---|---|
| `corr_many` | `CORR_SCENARIO=many`, rcllf:* and ros2:* |
| `corr_fanout` | `CORR_SCENARIO=fanout` |
| `corr_drop_seq` | `CORR_SCENARIO=one`, `RCLLF_TEST_TRACE_DROP_SEQ=publication:5` |
| `corr_skip_run_end` | `CORR_SCENARIO=one`, `RCLLF_TEST_TRACE_SKIP_RUN_END=1` |
| `corr_no_publication` | `CORR_SCENARIO=one`, every rcllf event except `publication` enabled |
| `corr_w3_missing` | `CORR_SCENARIO=one`, `RCLLF_TEST_CORR_DROP_SAMPLE=2`, `RCLLF_TAKE_TIMEOUT_MS=100`, both missing hooks registered (schema 1.2 `dispatch_end.cutoff` and `missing_hook`) |
| `sentry_fixed_ctf` | `metadata` and one event stream `rcllf_17` (one 4 KiB packet) of the sentry_pipeline fixed-input run `20261004T033917Z_lfc_sentry-fixed-input-v1_r0` (sha256 `cc557bb2…` and `bd4079df…`, as listed in its `SHA256SUMS`), for the trace-identity parser |
| `stock_sentry` | the sentry_pipeline under stock ROS 2 (no rcllf), 5 s (real CTF read: 0 rcllf events, 47127 ros2 events); `system.json`, `metadata.yaml` and the run manifest copied from the run directory |
| `fanin_gg` | G-G graph, one process: `fanin_order_example` `gg.launch.py` with its `lf/gg.execution.yaml` (5 ms), traced by the runtime suite's `traced_launch`, stopped by SIGINT 0.5 s after the 10th `gg_rx` delivery (830 events, 72 group dispatches). Capture after `colcon lf --package fanin_order_example`: `python3 scripts/record_fanin_golden.py <run_root>` |

The recording hosts' names are replaced by `host` and `workstation`; the CTF
`metadata` keeps its length (`hostname = "host"`).
