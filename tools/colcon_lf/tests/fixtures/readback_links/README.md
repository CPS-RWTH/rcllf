# Read-back fixtures of `test_readback_links.py`

Recorded from real runs in the dev container on 2026-12-11, never hand-edited.
`system.json` and `resolved_model.json` are what `colcon lf-analyze` and
`colcon lf-generate` wrote for `bringup.launch.py`; `readback_valid.json` is the
read-back file the generated program wrote at its start.

```bash
cd /workspace/packages
colcon lf-analyze --package <pkg> --format json
colcon lf-generate --package <pkg> --after-delay "1 msec"
colcon build --packages-select lf_generated_<pkg>_bringup
source install/setup.bash
RCLLF_READBACK_DIR=/tmp/rb timeout -s INT 8 \
  ros2 launch lf_generated_<pkg>_bringup lf_bringup.launch.py
```

| Directory | Run |
|---|---|
| `service_example` | two lfc delay reactors (the service request and response), no admitted edge |
| `fusion_example` | four admitted edges at 1 ms; the reconcile summary of the run reports every expectation `MATCHED` |

`readback_valid.json` is `/tmp/rb/rcllf_readback.<pid>.json`.
