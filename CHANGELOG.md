# Changelog

This file lists what each rcllf release contains. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and versions follow
[Semantic Versioning](https://semver.org/). Before 1.0.0:

- A **patch release** (`0.x.Y`) keeps the command line, the exit codes, the configuration
  file formats and the diagnostic codes. The same input and configuration give a program
  that runs the same callbacks at the same logical times. It fixes defects and may change
  the documentation. It may need the new container image, and its entry says so.
- A **minor release** (`0.X.0`) may change any of these. Its entry lists each such change
  under "Upgrade" with what to do.

The image `ghcr.io/cps-rwth/rcllf:<version>-deps` is the tested environment of the tag
`v<version>`. An entry names the versions the release was tested with.

## [0.3.2] - 2026-12-12

Patch release. reactor-c wakes the workers that went idle last, so with the default
worker count a program no longer spreads the reactions of a tag over all cores. The
`brake_fusion` simulator has two opt-in switches for a lower processor cost. The
container image changes: pull `0.3.2-deps` or run `docker compose build dev`, then run
`colcon lf` again.

Tested with ROS 2 Jazzy (apt snapshot 2026-10-05, `rclcpp` 28.1.22, Fast DDS 2.14.7),
`lfc` 0.12.1 and reactor-c `2f63540d` with the seven patches in
`third_party/patches/reactor-c/`.

### Added

- `rcllf_plant`: an inline Transactor, `Transactor(backend, Transactor::kInline)`, runs
  the backend on the caller's thread, with no plant thread and no step timeout. The
  `brake_fusion` simulator takes it with `plant_inline` (or `BF_PLANT_INLINE=1`), and
  `plant_step_log` (or `BF_PLANT_STEP_LOG=0`) turns off its per-step `plant_step` line.
  Both are off by default; with both on, the simulator publishes the same states at a
  lower processor cost.

### Fixed

- With the default worker count, 24 on a 24-core host, the Autoware reference system fell
  behind physical time and its smoke test failed with `worker_lag_exceeded` in 8 of 16
  runs. reactor-c woke any idle worker for the next reactions, so the reactions of a tag
  ran on all 24 cores, each core stayed at a low clock and the callbacks took 37% more
  CPU time. The new reactor-c patch `0011-scheduler_NP-wake-most-recently-idle-worker`
  wakes the workers that went idle last, and a worker that goes idle while a woken
  worker has not started yet runs in its place. 6 of 7 runs passed with it, against 1
  of 7 without it. Run `colcon lf` again after the update.

## [0.3.1] - 2026-12-11

Patch release. `rclcpp::shutdown()` called in a callback stops a converted program at
the logical time of that callback, and a federate that stops itself this way sends its
end-of-run counts. Run `colcon lf` again after the update.

Tested with ROS 2 Jazzy (apt snapshot 2026-10-05, `rclcpp` 28.1.22, Fast DDS 2.14.7),
`lfc` 0.12.1 and reactor-c `2f63540d` with the six patches in
`third_party/patches/reactor-c/`.

### Added

- `CLAUDE.md`: the repository rules for contributors and coding agents.
- `scripts/local_ci.sh` runs the test jobs of `.github/workflows/ci.yml` on your machine,
  one container per job. `CONTRIBUTING.md` has a section "Running CI locally".
- Repeat-run checks of shipped features in `scripts/`: action cancel and an external
  action server, `--after-delay` staleness, `bna_example`, the synchronizer output
  against stock ROS 2, and federated start, stop, SIGINT and timeout. `scripts/README.md`
  lists them.
- `fixtures/correspondence_fixture` ships its stop-tag and legacy-edge launch files.

### Changed

- Tests that skipped for missing recorded data run on fixtures recorded from real runs
  of `service_example`, `fusion_example` and `pubsub_example`, and on the semantic trace
  goldens of `tools/lf_eval/tests/semantic/golden/`.

### Fixed

- `rclcpp::shutdown()` called in a callback of a converted program stops the program at
  the logical time of that callback. No callback of that program runs after it. The ROS
  context stays valid until the program has sent its end-of-run counts, so
  `rclcpp::ok()` stays true until then. Before, the context shut down at once, so a
  federate that stopped itself this way could not send its end-of-run counts, and the
  federates that subscribe to it exited with code 3.

### Removed

- The `lf_eval` tests of the evaluation harness results (`test_results_eval.py`,
  `test_results_report.py`) and the skip helpers `tests/dev_only.py` of `colcon_lf` and
  `lf_eval`.

## [0.3.0] - 2026-12-10

Minor release. Every name that started with `ros2_lf_` now starts with `rcllf_`, so
environment variables, package names, the C and C++ API and log lines change; see
"Upgrade". Five more examples are public, and a synchronizer whose two inputs have
different delays converts. The container image changes: rebuild it or pull the new one.

Tested with ROS 2 Jazzy (apt snapshot 2026-10-05, `rclcpp` 28.1.22, Fast DDS 2.14.7),
`lfc` 0.12.1 and reactor-c `2f63540d` with the six patches in
`third_party/patches/reactor-c/`.

### Added

- Five more packages in `packages/src/`, each with a README and the commands to convert
  and run it: `external_send_example` (callbacks on external topics that send a service
  request or an action goal, and a lifecycle node on an external topic),
  `stamped_input_example` (an external topic anchored at `header.stamp`, with record and
  replay), `actuation_late_example` (an actuator command with an output deadline),
  `self_loop_example` (a node that subscribes to the topic it publishes) and the test
  fixture `fixtures/maxwait_chain_fixture` (a timer chain for the cutoff of a wait).
  The runtime test of the self loop under CPU overload and its CI smoke group ship with
  them.
- A two-input `ExactTime` or `ApproximateTime` synchronizer whose inputs have different
  `after` delays converts. Each message reaches the synchronizer at its publish time
  plus its own input's delay, and at one logical time input 0 goes first. The claim
  domain is now `mf-sync/2`. Generation warns with RCLLF-H003 `sync_queue_skew` when the
  input with the smaller delay can deliver at least the queue size of messages during
  the delay difference. The corpus format of `sync_oracle_showcase` takes `delays_ms`,
  and corpora U1 and U2 check the order against the library.

### Changed

- The test packages `correspondence_fixture`, `same_tag_fixture`, `take_skip_fixture`,
  `template_base_fixture` and `transient_local_fixture` moved from `packages/src/` to
  `packages/src/fixtures/`. Their package names stay.
- `third_party/patches/reactor-c/` holds six patches instead of ten. The four that only
  added a marker string (0003, 0004, 0006, 0008) are part of the fix they mark (0001,
  0002, 0005, 0007). The patched runtime is the same, byte for byte.
- The startup warning of a build with `-DRCLLF_CORR_TEST_HOOKS=ON` names the hook
  variables that are set.

### Fixed

- The resolved model's `sync.message_filters` record names the delay of an input whose
  topic a launch file remaps, and the queue size when the node reads it from a
  parameter. Both were empty.

### Upgrade

Every name that started with `ros2_lf_` now starts with `rcllf_`. The commands
(`colcon lf`, `ros2 lf`), the `execution.yaml` format and the `lf_generated_<name>` output
folders keep their names.

- **Environment variables.** `ROS2_LF_<NAME>` is now `RCLLF_<NAME>`: `RCLLF_TAKE_MODE`,
  `RCLLF_MAXWAIT_MS`, `RCLLF_TAKE_TIMEOUT_MS`, `RCLLF_EXEC_CONFIG`,
  `RCLLF_DISCOVERY_TIMEOUT_MS`, `RCLLF_MATCH_WARMUP_MS`, `RCLLF_XFED_CLOCK_BOUND_NS`,
  `RCLLF_XFED_CLOCK_SYNCHRONIZED`, `RCLLF_CLOCK_PUBLISH`, `RCLLF_TEST_START_DELAY` and
  `RCLLF_TEST_RESIGN_DELAY`. Rename them in your shell profile, Compose files and launch
  files. A converted program that still gets a `ROS2_LF_*` variable prints the new name
  and exits with code 2.
- **Packages.** `ros2_lf_binding` is `rcllf_binding` and `ros2_lf_msgs` is `rcllf_msgs`.
  Change `<depend>` and `find_package` lines that name them, `#include
  <ros2_lf_binding/ros2_lf_binding.h>` to `#include <rcllf_binding/rcllf_binding.h>`,
  and the message type `ros2_lf_msgs/msg/...` to `rcllf_msgs/msg/...` in recorded bags
  and tools.
- **Generated programs.** Run `colcon lf` again. A program generated by an older release
  calls `ros2_lf_*` functions and does not link against the new binding.
- **Log lines.** The lines the binding prints carry the new prefix (`rcllf_take_stats`
  instead of `ros2_lf_take_stats`, for example). Change scripts that search for them.
- **C and C++ API.** Functions `ros2_lf_*` are `rcllf_*`, macros `ROS2_LF_*` are `RCLLF_*`
  and the types `Ros2Lf*` are `Rcllf*`.
- **Diagnostic reason.** The RCLLF-H003 reason `sync_input_delay_unequal` is gone. Two
  synchronizer inputs with different delays now convert, and two links with different
  delays into one input are refused with `sync_input_delay_mixed`. Change scripts that
  search for the old reason.
- **Fixture paths.** Scripts that name `packages/src/<name>_fixture` for the five moved
  test packages use `packages/src/fixtures/<name>_fixture`.

### Removed

- `lf-eval check-runs`, `lf-eval fixed-input` and `lf-eval output-check`. They checked the
  runs of the paper evaluation. `lf-eval analyze`, `report`, `chain-latency`, `eval`,
  `list-metrics` and `sample-cpu` stay.
- Example parts no launch file or test used: five `basic_components` plugins
  (`dual_listener_node`, `dual_sub_timer_publisher_node`, `dual_timer_publisher_node`,
  `timer_and_subscription_node`, `timer_only_node`), the `gg_relay` variant of
  `fanin_order_example`, the `bringup` launch file of `fixtures/lifecycle_rebind_example`
  with its nodes and federation files, and `brake_fusion/config/t2/subs.fed.execution.yaml`.
- Two correspondence fault hooks of builds with `-DRCLLF_CORR_TEST_HOOKS=ON`, delayed
  delivery and skipped prediction, and their JSON hook log; no public test drives them.
  `RCLLF_TEST_CORR_DROP`, `RCLLF_TEST_XCORR_DROP_COMPLETE` and the drop-token, drop-sample
  and drain-delay hooks stay.
- The binding's compatibility overloads from before v0.1.0: `ros2_lf_register_node_erased`
  with three or four arguments and the non-template `ros2_lf_register_node(class_name,
  rclcpp::Node::SharedPtr, auto_transition)`. The template `rcllf_register_node` takes
  the same arguments, and generated code uses only the template.

## [0.2.3] - 2026-12-09

Tested with ROS 2 Jazzy (apt snapshot 2026-10-05, `rclcpp` 28.1.22, Fast DDS 2.14.7),
`lfc` 0.12.1 and reactor-c `2f63540d` with the ten patches in
`third_party/patches/reactor-c/`.

### Changed

- The README links the documentation site, maps the repository layout, names the paper and
  states how the repeatability properties are checked. `packages/`, `packages/lf-frame/`,
  `tools/` and `scripts/` have a README each.
- This file states what a patch and a minor release keep stable. `CONTRIBUTING.md` names
  the check behind each house rule and says where a contributor is credited.
- The support matrix names the evidence class of an example without an evaluation run
  `example-tested`. "Experimental" now only means outside the supported scope.
- The stated limits are shorter and link to the pages with the detail. Limit L4 is
  removed: it described runs of the paper evaluation and bounded no feature. The numbers
  L5 to L8 stay, and a number is never used for another limit.
- The documentation site has five tabs: Start, Tutorials, Use it on your system, Guarantees and
  Reference. Pages that covered one subject are merged, the FAQ is part of
  Troubleshooting, and the pages for contributors are in `docs/internals/` in the
  repository. Every page address of v0.2.2 redirects to its new place.
- [How the Guarantees Are Checked](docs/guarantees/evidence.md) lists the software a guarantee
  depends on.
- CI checks four more house rules: unused Python imports and variables (`ruff`), a limit of
  1500 lines per source file, spelling in the docs, and the links of every README.

## [0.2.2] - 2026-12-04

Patch release. A federate that cannot join through the RTI it reached retries at a
bounded rate and exits with the reason. The container image changes: rebuild it or pull
the new one.

### Fixed

- A federate that reaches an RTI of another federation, or an RTI that rejects it, closes
  the connection, waits 500 ms and connects again, until the connect timeout (1 minute).
  It then exits with the RTI address and the reason. Before, it retried on the closed
  connection without delay, wrote hundreds of megabytes of `Broken pipe` errors and, at
  the timeout, ran on as if it had joined. The fix is the reactor-c patch
  `third_party/patches/reactor-c/0010-federate-reconnect-after-failed-rti-attempt.patch`.

## [0.2.1] - 2026-12-04

Patch release. The bna_example run check agrees with correct one-process runs again, and
the MuJoCo download no longer fails a build on one network error.

### Fixed

- `python3 -m lf_eval.bna.schedule run.log` (the bna_example check) expected the samples
  of a one-process run at microstep 1, as in a federated run. The runtime admits them at
  microstep 0, so the check reported `input_mismatch at event 0` for every correct
  one-process run. The default mode now expects microstep 0, and the bna_example README
  table shows the one-process tags; `--mode federated` keeps microstep 1.
- `rcllf_plant` tries the MuJoCo download up to three times and checks its SHA-256 after
  each try. Before, one dropped connection failed the CMake configure step.
- `lf-eval analyze` reads the `rcllf` events of a run recorded with the `tracer` service
  (`docker/trace.sh`), whose LTTng trace sits in `ust/` of the run directory. Before, it
  found no `rcllf` events in such a run and reported its semantic analysis as
  `incomplete(analyzer_error:FileNotFoundError)`.

## [0.2.0] - 2026-12-03

Analyzer and runtime release. The analyzer reads node classes with a template base class,
a timer's first tick comes one period after the start, as in plain ROS 2, and a
`transient_local` sample published in a constructor reaches late subscribers. The timer
change moves the first tick of every generated timer, so this is a minor release.

### Added

- Node classes with a template base class (`class Echo : public EchoBase<Int32>`): the
  analyzer reads the base with the node's type arguments filled in. Forms it cannot read
  (value or template template parameters, parameter packs, a template base of the base,
  specialisations, members defined outside the class) stay refused with RCLLF-H015, and
  the message names the reason.
- `transient_local` publishers with depth 1 that publish in the node's constructor: the
  sample is replayed to each subscriber at the start tag, once, as plain ROS 2 delivers
  it once. Other depths are refused with the new hazard RCLLF-H018.
- CI runs the commands on docs pages marked `<!-- doccheck run -->` and compares their
  output with the output the page shows (`scripts/docs_check.py`).

### Changed

- The documentation is reorganized as a guided path in seven tabs: Getting Started, the
  eleven examples in order, Convert Your System, Concepts, Features and Reference. Every
  page was rewritten; new pages are How the Guarantees Are Checked, External Topics and
  lf-eval Metrics. The README follows the new Home page.
- A timer's first tick is one period after the start tag (before: at the start tag), as
  in plain ROS 2. An `execution.yaml` period override moves the first tick with it;
  `nodes.<node>.timers.<timer>.offset` still sets it explicitly.
- `colcon lf-analyze` exits 3 when every system was written but one has an
  unacknowledged error-class hazard; `colcon lf` and `docker/lf_build.sh` continue to
  generate.
- `colcon lf-analyze` refuses a launch file that failed to load (exit 1, no
  `system.json`) instead of writing a system with no nodes; `docker/lf_build.sh` stops on
  a system with 0 nodes.
- `--format all` writes SVG and PDF.
- Graph drawings and launch conditions in the analysis output are the same on every run
  of the same tree (launch conditions are written as, for example,
  `LaunchConfigurationEquals('sync_policy', 'approximate')`).

### Fixed

- `colcon lf-generate` reports an `execution.yaml` that fails to load (for example a
  timer name the node does not have) as `Error: invalid execution config: ...` and exits 1.
- Support Matrix L1: a cutoff between federates counts from the logical time of the
  publish, as the Missing Messages page says.
- A federate stopped by SIGINT or SIGTERM during its startup (for example when the RTI
  could not bind its port) exits 1 with a line naming the RTI address, instead of
  aborting with `terminate called after throwing`.
- A federated run stopped by `--timeout` no longer fails its delivery accounting on a
  `d = 0` link between federates.
- Analyzer: lambda service handlers get RCLLF-H012, create calls inside callback lambdas
  get RCLLF-H013, base classes defined in a header are read, `-D` flags in
  `target_compile_options` and `add_compile_definitions` are read without
  `compile_commands.json`, and a leftover `$(...)` in a launched node's name, namespace,
  remap or parameter refuses the launch file.
- `ros2 lf list` says `build failed` for a package whose build failed.
- `system_bringup` depends on `parameter_example`; `parameter_node.launch.py` takes a
  `params_file` argument.
- Generator warnings name the counters the run summary prints.

## [0.1.4] - 2026-12-01

Documentation release. Every public page is rewritten in the style of the 0.1.3
Quickstart: commands, recorded output and short explanations, without the defensive
asides. The generated code, the runtime and the command line are unchanged.

### Changed

- Getting started, guides, examples, features, reference and design pages: shorter
  openings, step headings, lists and tables in place of long paragraphs. Commands,
  recorded output and page addresses are unchanged; renamed headings keep their old
  anchors.

### Fixed

- Architecture page and design decision 0001: the binding leaves matched ROS 2 timers
  armed and no executor spins them; the pages said the timers are cancelled.
- Tracing page: `docker/trace.sh` does record `procname`, `vpid` and `vtid`.
- tf2 page: the sampler asks two of its requests on the same 30 ms tick.
- Your First LF Run: only the timer has a callback group; publishers have none.
- FAQ: the error for a package the first start did not build is
  `Package '<name>' not found`.
- CONTRIBUTING.md linked a Quickstart section that no longer exists.

## [0.1.3] - 2026-11-30

Quickstart and example release. The Quickstart is rewritten and gains a second example,
in which plain ROS 2 and rcllf deliver messages in a different order. The generated code,
the runtime and the command line are unchanged.

### Added

- `fanin_order_example`: two publishers, each in its own process, write one topic that one
  subscriber reads. Under plain ROS 2 the subscriber gets the messages in arrival order,
  which changes from run to run; under rcllf, in one process or in one process per node,
  the order is the same in every run. The first container start builds it.
- The fresh-clone gate (`scripts/fresh_clone_gate.sh`) runs that example under rcllf and
  checks the delivery order (step `tutorial-fanin`, `scripts/check_fanin_output.py`).

### Changed

- Quickstart: a requirements table, the plain ROS 2 run before the rcllf run, and a new
  step with two publishers and one subscriber. How to check a saved log of the first run
  moved to Your First LF Run.
- `colcon lf-analyze` reads each C++ translation unit in one pass; the analysis is the
  same and takes less time.
- The image's `dev` target includes `pytest-xdist`.

## [0.1.2] - 2026-11-27

Documentation release. Five reviewers read every page of the 0.1.1 user documentation
against what the tools print and what the code does, and ran the commands the pages
show. 0.1.2 fixes what they found and reorganizes the site. The generated code, the
runtime and the command line are unchanged.

### Added

- New pages: How rcllf Works, Installation, FAQ, Configure Execution, Publication
  Correspondence, Diagnostic Codes (every `RCLLF-H` and `RCLLF-R` code with its meaning
  and what to do) and Environment Variables.

### Changed

- Navigation: Getting Started, Guides, Examples, Concepts, Features, Reference, Project.
  Page addresses did not change, so existing links keep working.
- The `execution.yaml` page is now a reference only; the step-by-step part moved to the
  Configure Execution guide.
- Every example page has the same four parts: what it shows, the stock ROS 2 run, the
  rcllf run, and what to look at. Examples that the first container start does not build
  show their command with `-e ENTRYPOINT_PACKAGES=<package>`.
- The fast mode, plants and tracing pages were rewritten against what the tools do.

### Fixed

- Generated package names: the pages now give the real rule,
  `lf_generated_<package>_<system>`, where `<system>` comes from the launch file name.
- `colcon lf-analyze` writes SVG by default; PDF needs `--format pdf`.
- The Concepts pages describe the code the generator writes today.
- Known limits are stated where they apply: a federation that stops at an LF `--timeout`
  fails its end-of-run check (stop it with Ctrl-C instead), and fast mode does not run
  federations.
- Development-internal text (tracker numbers, plan codes, packages that are not part of
  the release) was removed from the user pages.

## [0.1.1] - 2026-11-26

Documentation fixes from a first-time-user test of 0.1.0: two testers followed the
README and the Getting Started pages from `git clone` to the first example output and
recorded where the pages disagreed with what the tools printed.

### Fixed

- `lf-fed-publisher` and `lf-fed-subscriber` (Compose): at `FED_TIMEOUT` the federate
  gets SIGINT instead of SIGTERM, so a working multi-container run stops the federation
  at one logical time and both federates resign; before, the peer reported
  `left the federation without resigning` and exited with an error. The federation page
  shows the expected end of such a run.
- Federation page: `ros2 lf launch` runs what the last `colcon lf` generated; running it
  without `--federate` brings back the one-process program.
- Quickstart: `ENTRYPOINT_PACKAGES=all` is passed with `docker compose run -e`; Compose
  does not forward it from the host shell.
- Quickstart: the first container start after `colcon lf` rebuilds the generated
  packages once; the page said later starts skip the build.
- Quickstart: `colcon lf` has four steps (analyze, configure, generate, build); the
  page shows both summary lines it prints, says why `pubsub_example` gives four
  generated packages, and that the "stderr output" is `lfc` progress output.
- Quickstart: the two `Bound` lines and the two stock `started.` lines may come in
  either order; the output checker's summary line and exit code are described.
- Quickstart: the timing paragraph names the cached base image and the host's cores.
- Tutorial and troubleshooting: the configure step, the analyzer's silent first half
  minute, the per-build trace manifest hash, the renamed publisher node and the
  compiler-warning count of the first start.
- `pubsub_example` page: its run command is labeled as the stock ROS 2 run.
- Docker reference: the `ENTRYPOINT_*` settings need `-e`; the `:dev` image tag is one
  per Docker host.

## [0.1.0] - 2026-11-25

The first public prototype of rcllf.

### Added

- `colcon lf` and its steps `lf-analyze`, `lf-generate` and `lf-build`: analyze a ROS 2
  Jazzy package (C++ `rclcpp` nodes and a Python launch file), generate a Lingua Franca
  program that runs the same callbacks in a fixed, repeatable order, and build it.
- `ros2 lf list` and `ros2 lf launch` to find and run the generated systems.
- Two supported deployments: every node in one process, and one process per node
  (`--federate per-node`) coordinated by the Lingua Franca runtime.
- The runtime binding (`ros2_lf_binding`) that drives unchanged node code from the
  generated program, built on a pinned `reactor-c` with the patches in
  `third_party/patches/`.
- Execution configuration files that set the take policy at the ROS to Lingua Franca
  boundary per node or per subscription.
- A Docker dev container with ROS 2 Jazzy, the Lingua Franca compiler and every tool
  preinstalled. This is the one supported install path, tested on x86_64 Linux.
- A five-step learning path: `pubsub_example`, `timer_example` and `service_example`,
  `lifecycle_example`, `fusion_example` (stock `message_filters` synchronizers), and the
  `brake_fusion` showcase, which runs the same node code under stock ROS 2 and under
  rcllf on a MuJoCo vehicle plant.
- Container images on `ghcr.io/cps-rwth/rcllf`, tagged per release: the
  `<version>-deps` image is the dev container of that release, with every dependency
  preinstalled.
- `scripts/fresh_clone_gate.sh`, which clones a release into an empty directory and
  checks that it builds, passes its tests, runs the quickstart with the documented
  output, and ships a current Support Matrix.
- The documentation site: getting started, examples, a guide for running your own
  workspace, features, design and reference pages, built with MkDocs.

### Experimental

These parts ship but are outside the supported scope. Expect rough edges.

- Per-process federation, a custom federation YAML, federation across hosts, and
  decentralized coordination.
- rcllf variants of `message_filters` (BNA synchronizer) and `tf2`.
- Tracing and trace analysis (`docker/trace.sh`, `lf-eval`, `ros2 lf eval`,
  `ros2 lf report`), the soundness check and the resolved-model reports.
- The plant replay (`RCLLF_PLANT_REPLAY`). MuJoCo is the only plant that ships.
- arm64 and NVIDIA Jetson boards.
- The example packages outside the learning path.
