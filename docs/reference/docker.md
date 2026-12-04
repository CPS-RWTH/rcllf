# Docker

rcllf runs in containers that `docker-compose.yml` defines. Look up which Compose
service does what, which settings change what the container start builds, which
images a release publishes and how the image is built. The first start is part of the
[Quickstart](../getting-started/index.md).

## Docker Compose services

`dev`, `lint`, `docs` and `tracer` need no flag. Every other service belongs to a
profile:

```bash
docker compose --profile <name> run --rm <service>
```

| Profile | Use it to | Before you run it |
|---|---|---|
| `lf` | build the examples as generated programs and test them with a short run | `docker compose build dev`, then start `dev` once so the workspace is built. `test-binding`, `analyzer`, `reviz` and `soundness-check` read `packages/build` and `packages/install` |
| `federation` | run a system as [several processes](../features/federation.md) with an RTI | `lf-build-federated` or `lf-build-federated-decentralized` before `lf-pubsub-federated`. The `rti` service before `lf-fed-publisher` and `lf-fed-subscriber` |

`docker compose --profile <name> config --services` lists the services of a profile.

### What each service does

| Service | Profile | What it does | Usage |
|---|---|---|---|
| `dev` | none | Interactive shell with the workspace mounted; builds the runtime and the default examples at its start | `docker compose run --rm dev` |
| `lint` | none | Runs `colcon test` (the lint checks) and exits | `docker compose run --rm lint` |
| `docs` | none | Serves this documentation with `mkdocs serve` | `docker compose up docs` |
| `tracer` | none | Starts an LTTng session that [captures the events of every container](../features/tracing.md#recording-a-trace) | `docker compose up tracer` |
| `lf-build` | `lf` | Runs `colcon lf` for each package you name (default `pubsub_example`) and smoke-tests the result | `docker compose --profile lf run --rm lf-build [PACKAGE...]` |
| `analyzer` | `lf` | `colcon lf-analyze --format all` over every package | `docker compose --profile lf run --rm analyzer` |
| `reviz` | `lf` | `colcon lf-analyze --viz-only --format all`: redraws the visualizations from existing `system.json` files | `docker compose --profile lf run --rm reviz` |
| `soundness-check` | `lf` | Analyzes, runs the system for a bounded time under tracing and [compares the traced topology with the model](../features/soundness.md). Advisory (exit 0) unless `SOUNDNESS_STRICT=1` | `docker compose --profile lf run --rm soundness-check` |
| `test-binding` | `lf` | Builds `ros2_lf_binding` with `BUILD_TESTING=ON` and runs its gtests | `docker compose --profile lf run --rm test-binding` |
| `colcon-lf-test` | `lf` | Runs the `tools/colcon_lf` pytest suite in the dev container and tees its output to `output/colcon-lf-test.log` | `docker compose --profile lf run --rm colcon-lf-test` |
| `rti` | `federation` | The LF run-time infrastructure daemon that coordinates logical time between federates; start it before any federate | `docker compose --profile federation up -d rti` |
| `lf-build-federated` | `federation` | Builds `pubsub_example` as a 2-federate system with centralized coordination | `docker compose --profile federation run --rm lf-build-federated` |
| `lf-pubsub-federated` | `federation` | Runs that system; the launch file starts its own RTI. Needs `lf-build-federated` first | `docker compose --profile federation run --rm lf-pubsub-federated` |
| `lf-build-federated-decentralized` | `federation` | The same build with decentralized coordination from `federation.yaml` | `docker compose --profile federation run --rm lf-build-federated-decentralized` |
| `lf-pubsub-federated-decentralized` | `federation` | Runs the decentralized build for up to 30 s | `docker compose --profile federation run --rm lf-pubsub-federated-decentralized` |
| `lf-fed-publisher`, `lf-fed-subscriber` | `federation` | One federate each, for separate terminals; they connect to the `rti` service and run for `FED_TIMEOUT` seconds (default 60), then get SIGINT | `docker compose --profile federation run --rm lf-fed-publisher` |

### Shared configuration

All services share one base, the `x-common` YAML anchor in `docker-compose.yml`:

- The same Dockerfile build target, `deps`.
- The workspace mount `.:/workspace`. `/workspace` in the container is your checkout.
- The process list and the shared memory of the host (`pid: host`, `ipc: host`). One
  tracing session can therefore record every container.
- The network of the host (`network_mode: host`), for DDS discovery. Other ROS 2
  systems on your network see the nodes. Set `ROS_DOMAIN_ID` on the host to keep them
  apart.
- The shared volume `lttng-run` as `LTTNG_HOME`, for one LTTng session daemon.
- The user `vscode` (uid 1000). Output files belong to uid 1000, which is your host
  user on most single-user Linux machines. With another host uid, take the files back
  with `sudo chown -R "$(id -u):$(id -g)" packages output`.

## The container start { #entrypoint }

`docker/entrypoint.sh` runs at every container start:

1. It stops with exit code 1 when `third_party/reactor-c` is empty, which is a clone
   without the submodule. It prints the fix,
   `git submodule update --init third_party/reactor-c`.
2. It sources `/opt/ros/jazzy/setup.bash`.
3. It builds the selected packages with `colcon build --symlink-install`. This step
   runs only when a file under `packages/src`, `packages/lf-frame` or
   `packages/lf-generated` is newer than the stamp of the last successful build.
4. It sources the workspace.
5. It installs the Python tools of the repository (`colcon-lf`, `ros2 lf`, `lf-eval`)
   in editable mode. This step is skipped when they are installed. `~/.local` is the
   named Compose volume `vscode-local`, so the install runs once per volume.
6. It runs the command of the container.

The image's `/entrypoint.sh` runs the copy in the mounted workspace, so an edit to
`docker/entrypoint.sh` takes effect without a new image.

### Build settings

| Variable | Default | Effect |
|---|---|---|
| `ENTRYPOINT_PACKAGES` | `examples` | Which packages step 3 builds. `examples`: the runtime (`ros2_lf_binding`), the default examples (`pubsub_example`, `timer_example`, `service_example`, `lifecycle_example`, `fusion_example`, `brake_fusion`, `fanin_order_example`) and what they depend on, plus every generated `lf_generated_*` package. `all`: every package. A list such as `"pubsub_example my_robot"`: those packages and what they depend on |
| `ENTRYPOINT_FORCE_BUILD` | unset | `1` always builds |
| `ENTRYPOINT_SKIP_BUILD` | unset | `1` never builds |
| `ENTRYPOINT_FORCE_PIP` | unset | `1` installs the Python tools again |
| `ENTRYPOINT_PARALLEL_WORKERS` | `2` | `colcon build --parallel-workers` |
| `MAKEFLAGS` | `-j3` | Compiler jobs per package. A value set by the caller is kept |

`docker-compose.yml` passes `ENTRYPOINT_PARALLEL_WORKERS` and `MAKEFLAGS` to every
service that builds, with the defaults 2 and `-j3`. Every build, also in `lint` and the
`lf-build*` services, therefore runs at most 2 packages with 3 compiler jobs each and
prints both values when it starts. Set the two variables in the host shell or with
`-e`. The `ENTRYPOINT_PACKAGES`, `ENTRYPOINT_FORCE_BUILD`, `ENTRYPOINT_SKIP_BUILD` and
`ENTRYPOINT_FORCE_PIP` variables reach the container only with `-e`:

```bash
docker compose run --rm -e ENTRYPOINT_PACKAGES=all dev
```

### Building more packages

A package outside the default selection is not built, and its launch fails:

```text
$ docker compose run --rm dev ros2 launch action_example bringup.launch.py
Package 'action_example' not found: "package 'action_example' not found, searching: ['/workspace/packages/install/timer_example', '/workspace/packages/install/service_example', ...
```

Name the package in `ENTRYPOINT_PACKAGES`. The start then builds it and the packages
it depends on:

```bash
docker compose run --rm -e ENTRYPOINT_PACKAGES="action_example" dev ros2 launch action_example bringup.launch.py
```

## Pulling pre-built images

Each release publishes
[one image per build target](../getting-started/installation.md#the-images), tagged
`<version>-<target>`:

```bash
docker pull ghcr.io/cps-rwth/rcllf:0.2.2-deps      # what the Compose services run
docker pull ghcr.io/cps-rwth/rcllf:0.2.2-dev       # dev target, without the packages' dependencies
docker pull ghcr.io/cps-rwth/rcllf:0.2.2-tracing   # tracing target
docker pull ghcr.io/cps-rwth/rcllf:0.2.2-base      # base target
docker pull ghcr.io/cps-rwth/rcllf:0.2.2-lf-rti    # the RTI alone (the rti service)
```

The Compose services expect the `deps` target under the local name
`ghcr.io/cps-rwth/rcllf:dev`. Give the pulled image that name, and Compose uses it
and does not build:

```bash
docker tag ghcr.io/cps-rwth/rcllf:0.2.2-deps ghcr.io/cps-rwth/rcllf:dev
```

Do not run `docker compose pull dev`. The `:dev` tag in the registry is the `dev`
target, which lacks the packages' dependencies.

## Building images locally

```bash
# Build the default (deps) target
docker compose build dev

# Build a specific target
docker build -f docker/Dockerfile --target tracing -t rcllf:tracing .
```

## Tracing several containers { #multi-container-tracing }

The `tracer` service records the LTTng events of every container in one session. The
commands to start it, record and stop are in
[Record and Analyze a Trace](../features/tracing.md#recording-a-trace).

## How the image is built

The Dockerfile is a multi-stage build. Four stages build on each other in a line, and one stage branches off `base`:

```text
base -> tracing -> dev -> deps
base -> lf-rti
```


### Stage 1: `base`

- **From:** `mcr.microsoft.com/devcontainers/base:ubuntu-24.04`
- **Adds:** ROS 2 Jazzy (ros-base), colcon, rosdep, pip. The ROS 2 binaries come from
  one dated snapshot of the ROS apt repository, so a rebuild installs the same
  binaries

### Stage 2: `tracing`

- **From:** `base`
- **Adds:** the LTTng tools, `ros-jazzy-tracetools`, `ros-jazzy-tracetools-trace` and
  `stress-ng`
- **Adds the user `vscode` to the group `tracing`**, so tracing runs without root

### Stage 3: `dev`

- **From:** `tracing`
- **Adds:** the ament lint and format tools, clang-format, cppcheck, uncrustify,
  flake8, pytest, `graphviz`, the `libclang` Python wheel, MkDocs, OpenJDK 21 with
  `lfc` v0.12.1, `actionlint` and the RTI binary
- **LF runtime:** the C runtime of `lfc` with the files under `third_party/patches`
  applied. `colcon lf-generate` refuses an image that is older than the patches of the
  checkout

#### The check for the patched LF runtime

`lfc` compiles every generated program against the copy of the LF C runtime inside its
`lib/core-<version>.jar`. The image build applies the patches under
`third_party/patches/reactor-c/` to that copy. Each patch puts a marker string into
the compiled program, and rcllf marks a run as invalid when a marker is missing.

Three places check the `lfc` install and refuse a runtime without the patches:

- `colcon lf-generate`, before it generates.
- The `CMakeLists.txt` of a generated package, before it calls `lfc`. A build of a
  generated package in an old image therefore fails too.
- `colcon lf-build`.

A package generated before this check existed has no check in its `CMakeLists.txt`.
Generate it again, or build it with `colcon lf-build`.

The check uses the `lfc` named by the environment variable `LFC`, or
`/opt/lfc/bin/lfc` when the variable is not set. `LFC` must be an absolute path, or a
bare program name with a `PATH` of absolute entries only. A relative path is refused,
because the check and the build run in different folders and could find two different
programs.

### Stage 4: `deps`

- **From:** `dev`
- **Adds:** the rosdep dependencies of all packages in `packages/src/`
- **Sets `USER vscode`.** All containers run as the user `vscode` (uid 1000)
- **Caching:** this stage is built again only when a `package.xml` file changes


### Stage 5: `lf-rti`

- **From:** `base`
- **Adds:** the RTI, the LF process that coordinates logical time between federates,
  built from `third_party/reactor-c`
- **Used by:** the `rti` Compose service. The `dev` and `deps` stages hold the RTI
  binary too, so a generated launch file can start an RTI itself

### Layer order

The Dockerfile orders its layers from rarely changed to often changed:

1. System packages come first.
2. The rosdep dependencies are a stage of their own, because they change with the
   `package.xml` files.
3. The source code is mounted when the container runs, in place of a copy in the
   image.

A change to the source code never builds the image again. The container start runs
`colcon build` when sources changed.
