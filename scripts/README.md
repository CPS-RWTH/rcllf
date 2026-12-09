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

`ci/` holds one script per CI job. A workflow step and a local run call the same script.
`tests/` holds the tests of the scripts.
