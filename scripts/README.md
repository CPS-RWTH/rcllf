# scripts/: lint, format and checks

Scripts you run:

| Script | Use |
|---|---|
| `format.sh` | Fixes C++ formatting (`ament_uncrustify`). |
| `lint.sh [package]` | Runs the linters of `colcon test`. |
| `docs_check.py` | Runs the command blocks of the documentation pages and compares their output. |
| `reviz.py` | Redraws the diagrams of an extracted model (`system.json`) without the container. |
| `soundness_check.sh` | Runs the soundness check (experimental). |
| `fresh_clone_gate.sh` | Clones a repository and commit, then builds, tests and runs the tutorials in the container image. |
| `rosdep_install.sh` | Installs the workspace's rosdep dependencies. |

Checks that CI calls: `check_punctuation.py`, `check_file_size.py`, `check_doc_links.py`,
`check_library_names.py`, `check_test_shards.py`, `check_tutorial_output.py` and
`check_fanin_output.py`.

Repeat-run checks of shipped features, run in the dev container after a build:

| Script | Checks |
|---|---|
| `action_cancel_runs.sh`, `check_action_cancel.py` | Repeated runs of the action cancel launch and their output. |
| `action_external_runs.sh`, `check_action_external.py`, `action_tags.py` | An action server outside the program. |
| `after_delay_staleness.sh`, `after_delay_staleness.py` | What the subscriber reads with `--after-delay 0` and with `1 msec`. |
| `bna_runs_check.sh` | Repeated `bna_example` runs against the expected stream and their replay. |
| `concurrent_test_loop.sh` | A test binary run as concurrent loops; keeps the log of every failing run. |
| `crash_backtrace.c` | An `LD_PRELOAD` handler that prints the backtrace of a crash. |
| `fed_*_check.sh`, `fed_staggered_start.sh`, `late_federate_smoke.sh` | Federated start, stop, SIGINT and timeout. |
| `sync_stock_oracle.sh` | The synchronizer output against stock ROS 2. |

`record_semantic_golden.sh` and `record_fanin_golden.py` record the test fixtures of
`tools/lf_eval/tests/semantic/golden/` and `scripts/tests/fixtures/fanin/`.

`ci/` holds one script per CI job. A workflow step and a local run call the same script.
`tests/` holds the tests of the scripts.
