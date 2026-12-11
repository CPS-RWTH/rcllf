# rcllf

Guide for contributors and coding agents working in this repository. `CONTRIBUTING.md`
holds the contribution route, the test table and the house style in full.

## Project identity

| | |
|---|---|
| What | ROS 2 and Lingua Franca integration for deterministic, real-time reactive systems: `colcon lf` extracts a ROS 2 system, generates an LF program for it and runs the nodes under LF's logical time |
| Repository | CPS-RWTH/rcllf |
| License | Apache-2.0 (`LICENSE`, third-party components in `NOTICE`) |
| Headers | Every C/C++, Python, CMake, YAML and shell file starts with the copyright header below |

```python
# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
```

C and C++ files use the same text with `//` comments. A shell script puts it after the
`#!` line.

## Repo map

- `packages/`: the colcon workspace root.
  - `packages/src/`: example packages and the test fixture packages (`packages/src/fixtures/`).
  - `packages/lf-frame/rcllf_binding/`: the LF runtime binding, built on the
    `third_party/reactor-c` submodule with the patches in `third_party/patches/`.
    Public API in `packages/lf-frame/rcllf_binding/include/rcllf_binding/rcllf_binding.h`;
    the runtime in `packages/lf-frame/rcllf_binding/src/runtime.cpp`,
    `packages/lf-frame/rcllf_binding/src/node_binding.cpp` and
    `packages/lf-frame/rcllf_binding/src/reaction_dispatch.cpp`.
  - `packages/lf-frame/`: also `rcllf_msgs`, `rcllf_plant`, and the experimental
    `rcllf_message_filters` and `rcllf_tf2`.
  - The CLI writes its analysis and generated packages under `packages/` (gitignored).
- `tools/colcon_lf/`: the `colcon lf`, `colcon lf-analyze`, `colcon lf-generate` and
  `colcon lf-build` verbs. Generator: `tools/colcon_lf/colcon_lf/generation/`, the LF
  package emitter `tools/colcon_lf/colcon_lf/verb/generate_lfc.py`, federation in
  `tools/colcon_lf/colcon_lf/federation/`.
- `tools/ros2lf/`: the `ros2 lf` command. `tools/lf_eval/`: trace metrics and reports.
- `docker/`: the multi-target `docker/Dockerfile`, `docker/entrypoint.sh`, the LTTng
  script `docker/trace.sh`.
- `docs/`: the MkDocs site. One folder per tab: `docs/start/`, `docs/tutorials/`,
  `docs/guides/`, `docs/guarantees/`, `docs/reference/`. Contributor pages are in
  `docs/internals/`, which the site build excludes.
- `scripts/`: format, lint and check helpers; `scripts/ci/` holds one script per CI job
  step; `scripts/tests/` tests them.
- `.github/workflows/`: CI. `.github/workflows/ci.yml` is the gate.

Where the code lives in more detail: `docs/internals/code-structure.md`, the runtime
binding in `docs/internals/binding.md`.

## Build and run

Docker is the preferred environment. All services share the host PID and IPC namespaces
for LTTng tracing and run as `vscode` (uid 1000). Long commands run in the background
with `timeout --kill-after=5 <n>`; read `${PIPESTATUS[0]}` when piping.

```bash
git submodule update --init third_party/reactor-c
docker compose build dev                               # build the dev image
docker compose run --rm dev                            # enter the dev container
docker compose run --rm -e ENTRYPOINT_PACKAGES=all dev # ... and build every package
docker compose run --rm lint                           # lint only
mkdocs build --strict                                  # docs build
```

The entrypoint builds the runtime and the example packages on first start and skips the
colcon build when the sources are unchanged; `ENTRYPOINT_FORCE_BUILD=1` forces it. The
test and lint commands need every package built (`ENTRYPOINT_PACKAGES=all`).

`docker compose run` never rebuilds the local `ghcr.io/cps-rwth/rcllf:dev` image. After
a change to `docker/` or `third_party/patches/`, run `docker compose build dev`;
`colcon lf-generate` refuses an image whose lfc lacks the configured reactor-c patches.

### LF pipeline (analyze, generate, build, run)

```bash
cd packages && source install/setup.bash
colcon lf                                   # full pipeline, all packages
colcon lf --package pubsub_example          # one package
colcon lf-analyze                           # the steps one by one
colcon lf-generate
colcon lf-build
source install/setup.bash
ros2 lf list
ros2 lf launch pubsub_example bringup
```

Federated programs: `colcon lf-generate --federate per-node` (or `per-process`, or a
`federation.yaml` path), see `docs/guides/federation.md`. To redraw a topology without
Docker: `python3 scripts/reviz.py <system.json> --format svg`.

### Docker services

Core services need no flag; the others need `--profile <name>`. Examples need no
service: `docker compose run --rm dev ros2 launch <pkg> <file>`.

| Profile | Command | What it does |
|---|---|---|
| core | `docker compose run --rm dev` | dev container |
| core | `docker compose run --rm lint` | the linters of `scripts/lint.sh` |
| core | `docker compose up docs` | `mkdocs serve` on port 8000 |
| core | `docker compose up tracer` | LTTng session that traces every container |
| `lf` | `docker compose --profile lf run --rm lf-build pubsub_example` | analyze, generate, build and smoke-run the named packages |
| `lf` | `docker compose --profile lf run --rm test-binding` | gtests of `rcllf_binding` |
| `lf` | `docker compose --profile lf run --rm colcon-lf-test` | the `colcon_lf` suite |
| `lf` | `docker compose --profile lf run --rm soundness-check` | topology check of a traced run against the model |
| `lf` | `docker compose --profile lf run --rm analyzer` | `colcon lf-analyze --format all` over the workspace |
| `lf` | `docker compose --profile lf run --rm reviz` | the topology drawings only (`colcon lf-analyze --viz-only`) |
| `federation` | `docker compose --profile federation up -d rti` | LF RTI, started before any federate |
| `federation` | `docker compose --profile federation run --rm lf-build-federated` | build `pubsub_example` as two federates |
| `federation` | `docker compose --profile federation run --rm lf-pubsub-federated` | run it |
| `federation` | `docker compose --profile federation run --rm lf-build-federated-decentralized` | the same with decentralized coordination |
| `federation` | `docker compose --profile federation run --rm lf-pubsub-federated-decentralized` | run it |
| `federation` | `docker compose --profile federation run --rm lf-fed-publisher` | one federate per container |
| `federation` | `docker compose --profile federation run --rm lf-fed-subscriber` | the other federate |

## Verification

Before claiming a change works, run the command that proves it and read its output.

```bash
# Python tooling
cd tools/colcon_lf && python3 -m pytest tests/ -v
cd tools/lf_eval && python3 -m pytest tests/ -v
cd tools/ros2lf && python3 -m pytest test/ -v
python3 -m pytest -q scripts/tests

# Packages and C++ (dev container)
cd packages && colcon build --symlink-install && colcon test && colcon test-result --verbose

# Lint of any C++, XML or CMake change (auto-fix first with scripts/format.sh)
scripts/lint.sh

# CI workflow changes: CI must not be the first parser (actionlint is in the dev image)
actionlint

# Docs
mkdocs build --strict
python3 scripts/check_punctuation.py
```

**Output verification is binding.** Every feature or fix runs the generated system and
checks its actual output (published values, dispatch order, trace events, generated text)
against independently derived expected values. Passing unit tests do not verify output.
Record test fixtures from real runs instead of writing them by hand.

**Before push.** GitHub CI is the gate: nothing merges without CI green on the head
commit. Before a push, run the test suites the change touches as whole files (no `-k`
filter) and the lint of touched C++, CMake and XML. When a CI job is red, reproduce it
with `scripts/local_ci.sh --jobs <job>`, fix, push.

## Code standards

- C++: Google style, checked by `ament_cpplint` and `ament_uncrustify`; XML by
  `ament_xmllint`; CMake by `ament_lint_cmake`. `scripts/format.sh` fixes,
  `scripts/lint.sh` checks.
- Every package passes `colcon test`, which runs the ament linters.
- Python in `tools/` and `scripts/`: `ruff check tools scripts`.
- A source file has at most 1500 lines (`python3 scripts/check_file_size.py`).
- Docs prose: no em or en dashes.
- Commits: conventional commits, `type(scope): summary`.

## Technical rules

- reactor-c builds with `-Werror`, and `NDEBUG` strips its asserts: check a Release
  build's flags in the build's compile_commands.json, not in the CMake cache.
- A test that proves a bug is gone must fail, before the fix, with the message the bug
  produces, not just fail.
- A test feeder that publishes and then exits calls `wait_for_all_acked()` first: a
  destroyed reliable writer drops samples that are not yet acknowledged.
- Never `seek` a file that a running child process writes to (shared offset); poll it
  with `os.pread`.
- Hunt a rare crash under its exact conditions with the preloaded handler of
  `scripts/crash_backtrace.c`, not a debugger, and keep every crashing run's log.
- GitHub Actions sets `HOME` to `/github/home` in container jobs: caches under `/root`
  are not seen there.

## Git safety

- Check `git status` before `git add .`, and stage only your own files.
- Do not use `git stash` in a clone that other sessions or worktrees share: the stash
  stack is shared, and a `pop` can take someone else's changes. Commit work in progress
  instead.
- Before `reset`, `clean`, `fetch --prune` or a delete, list what it will touch.
- Do not run `scripts/format.sh` over the whole repository while other uncommitted edits
  are alive.

## Communication

- A claim carries its evidence: say what ran ("pytest 34/34", "CI green on `<sha>`"), or
  say UNTESTED.
- Numbers come from a completed run's own output, never from an estimate.
- If a claim turns out wrong, correct it in one sentence.
- Plain words; explain a term the reader may not know.
