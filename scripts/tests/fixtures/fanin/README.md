# fanin fixtures

The first 60 `gg_rx` lines of four recorded runs of `fanin_order_example`
`gg.launch.py`, for `scripts/tests/test_check_fanin_output.py`. Recorded 2026-11-30 in
the dev container (two runs per arm), each run stopped after 3 s (6 s per node):

```bash
ros2 launch fanin_order_example gg.launch.py                       # stock-1, stock-2
colcon lf --package fanin_order_example
ros2 launch lf_generated_fanin_order_example_gg lf_gg.launch.py    # lf-1
colcon lf-generate --package fanin_order_example --federate per-node
colcon lf-build --package fanin_order_example
ros2 launch lf_generated_fanin_order_example_gg_federated lf_gg_federated.launch.py  # fed-1
grep gg_rx <log> | head -60 > <fixture>
```
