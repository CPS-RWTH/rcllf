# Install

rcllf runs in a Docker container that holds ROS 2 Jazzy, the Lingua Franca compiler
`lfc` and the rcllf tools. You clone the repository, build or pull the image, and start
the `dev` service on x86_64 Linux. arm64 boards build the image themselves.

## Requirements

- **Git**, to clone the repository and its one submodule.
- **[Docker](https://docs.docker.com/get-docker/) 20.10 or later** with
  **[Docker Compose](https://docs.docker.com/compose/install/) v2 or later**. This is
  the `docker compose` command. The old `docker-compose` does not work.
- **Disk.** The image is about 3.5 GB on disk, and about 850 MB as a download when you
  pull it. The build output goes into your checkout under `packages/build` and
  `packages/install`. With most packages built, `packages/build` was 2.3 GB and
  `packages/install` 190 MB.
- **Memory.** About 8 GB free.
- **CPU.** The build in the container runs at most 2 packages at once with 3 compiler
  jobs each. With fewer than 6 cores the build takes longer.
- **Network on the first run**, to clone, and to pull or build the image.
- **Fast DDS.** rcllf needs the ROS 2 middleware Fast DDS (`rmw_fastrtps_cpp`). The
  container sets it. Do not set another `RMW_IMPLEMENTATION`.

!!! warning "The container is visible on your network"

    Other ROS 2 systems on your network can see the nodes in the container, and the
    nodes can see them. The container uses the network, the process list and the
    shared memory of the host (`network_mode: host`, `pid: host`, `ipc: host`). Pick a
    domain of your own:

    ```bash
    ROS_DOMAIN_ID=37 docker compose run --rm dev
    ```

## Clone and start the container { #clone-and-first-start }

```bash
git clone --branch v0.2.3 https://github.com/CPS-RWTH/rcllf.git
cd rcllf
git submodule update --init third_party/reactor-c
docker compose build dev
docker compose run --rm dev
```

`docker compose build dev` builds the image. `docker compose run --rm dev` builds the
rcllf runtime and the default examples, then opens a shell in `/workspace`, which is
your checkout. The image build and the first start take a few minutes each. The
[Quickstart](quickstart.md) continues in that shell.

Your own packages go into `packages/src/`;
[Run rcllf on Your Workspace](../guides/run-on-your-workspace.md) takes one through the
steps.

### Pull the image instead of building it { #pulling-pre-built-images }

A release publishes the image. Pull the `deps` tag of the release you checked out and
give it the name Compose uses. Compose then uses it and does not build:

```bash
docker pull ghcr.io/cps-rwth/rcllf:<version>-deps
docker tag ghcr.io/cps-rwth/rcllf:<version>-deps ghcr.io/cps-rwth/rcllf:dev
```

!!! warning "The name `:dev` means the `deps` target on your machine"

    Compose does not use a version tag. Every service that runs your code uses the
    one name `ghcr.io/cps-rwth/rcllf:dev`, and on your machine this name must hold the
    [`deps` target](#the-images).

    - Do not run `docker compose pull`. It fetches the published `dev` tag, which is
      another target and lacks the system packages that the example packages need.
    - Use the image of the release you checked out.
    - The name is one tag per Docker host. Two checkouts of different releases
      overwrite each other's image.

### What the first start builds { #what-the-first-start-builds }

The first `docker compose run --rm dev` builds:

- the rcllf runtime (`ros2_lf_binding`),
- these examples and what they depend on: `pubsub_example`, `timer_example`,
  `service_example`, `lifecycle_example`, `fusion_example`, `brake_fusion` and
  `fanin_order_example`,
- the generated `lf_generated_*` packages that an earlier `colcon lf` left in the
  workspace.

Later starts build again only when a file under `packages/src`, `packages/lf-frame` or
`packages/lf-generated` changed.

A package outside this selection is not built, and its launch fails:

```text
$ docker compose run --rm dev ros2 launch action_example bringup.launch.py
Package 'action_example' not found: "package 'action_example' not found, searching: ['/workspace/packages/install/timer_example', '/workspace/packages/install/service_example', ...
```

Name the package in `ENTRYPOINT_PACKAGES` and pass the variable with `-e`. The start
then builds the named packages and the packages they depend on:

```bash
docker compose run --rm -e ENTRYPOINT_PACKAGES="action_example" dev ros2 launch action_example bringup.launch.py
docker compose run --rm -e ENTRYPOINT_PACKAGES="system_bringup" dev
docker compose run --rm -e ENTRYPOINT_PACKAGES=all dev      # every package
```

The `-e` is needed. Compose does not forward the variable from your shell.
[Build settings](#build-settings) lists the other variables of the container start.

## Update to a new release

The [changelog](https://github.com/CPS-RWTH/rcllf/blob/main/CHANGELOG.md) lists the
changes of each release. To update, check out the new tag and get the matching image.
Your own packages under `packages/src/` stay where they are.

```bash
git fetch --tags
git checkout v<new-version>
git submodule update --init third_party/reactor-c
docker compose build dev      # or pull <new-version>-deps and tag it as :dev
docker compose run --rm dev
```

The first start after the update builds again what changed. A generated package from
before the update comes from the old generator, so run `colcon lf` again for each
system you converted.

## Platforms

| Where | Status |
|---|---|
| x86_64 (amd64) Linux with Docker | Supported. Tested. |
| arm64, NVIDIA Jetson | Experimental. See [arm64 and NVIDIA Jetson](#arm64-and-nvidia-jetson). |
| A host with ROS 2 Jazzy and no Docker | Not supported. See [Without Docker](#without-docker). |
| macOS, Windows | Not tested. |

### Without Docker { #without-docker }

rcllf is supported and tested only in the container. The image installs what
[How the image is built](#how-the-image-is-built) lists.

Two parts run on a host with Python 3 alone: the documentation site and the tests of
the trace tool `lf_eval`. Their commands are in
[CONTRIBUTING](https://github.com/CPS-RWTH/rcllf/blob/main/CONTRIBUTING.md).

## arm64 and NVIDIA Jetson { #arm64-and-nvidia-jetson }

A release publishes images for amd64 only, so on an arm64 board you build the image and
the workspace on the board itself. The image is the same Ubuntu 24.04 and ROS 2 Jazzy
image as on x86_64. It uses the CPU only, without CUDA and without an L4T base image.
It was tested on this board:

| | |
|---|---|
| Board | NVIDIA Jetson Orin NX, 8 Cortex-A78AE cores in two clusters of 4 |
| System | JetPack 6, L4T R36.4.7, Ubuntu 22.04 host |
| Docker | 29 |

### Build the image on the board

Build without emulation and without a registry:

```bash
docker buildx build --builder default --load --target deps \
  -t rcllf-arm64:deps -f docker/Dockerfile .
```

On the Orin NX the `deps` target took about 6 minutes. Two downloads differ from
x86_64, and the build picks them by the architecture of the build machine:

| Piece | arm64 choice |
|---|---|
| lfc 0.12.1 | the official `lf-cli-0.12.1-Linux-aarch64` bundle, checked against its SHA-256 |
| MuJoCo 3.14.0 | `brake_fusion` and every other MuJoCo package download the `linux-aarch64` tarball and check its SHA-256 |

Give the image the name Compose uses:

```bash
docker tag rcllf-arm64:deps ghcr.io/cps-rwth/rcllf:dev
```

Then continue as on x86_64 from `docker compose run --rm dev` on. The first start
builds the default packages.

### Build the whole workspace

To build all packages as a Release build, start one container that stays up and build
inside it. `ENTRYPOINT_SKIP_BUILD=1` turns off the build of the default packages at the
start, because the next command builds everything:

```bash
docker run -d --name rcllf-bf --network host --pid host --ipc host \
  -e ENTRYPOINT_SKIP_BUILD=1 -v "$PWD":/workspace rcllf-arm64:deps sleep infinity
docker exec rcllf-bf bash -c 'source /opt/ros/jazzy/setup.bash && cd packages && \
  colcon build --parallel-workers 2 --cmake-args -DCMAKE_BUILD_TYPE=Release'
```

On the Orin NX the full workspace of 45 packages built in about 15 minutes. Run the
rcllf steps in the same container, as on x86_64:

```bash
docker exec -it rcllf-bf bash -l
# inside the container:
source /opt/ros/jazzy/setup.bash
cd packages && source install/setup.bash
colcon lf --package brake_fusion && source install/setup.bash
```

### Floating point

`brake_fusion` is built with the compiler flag `-ffp-contract=off`, so its nodes give
the same numbers on arm64 and on x86_64.
Build your own packages with this flag when you need the same numbers on both. Without
it, GCC on arm64 joins `a * b + c` into one instruction that rounds once, and an x86_64
build rounds twice.

### Pin the processes for measurements

The two core clusters of the Orin NX share no L3 cache. For a timing measurement, run
the application on cluster 1 (cores 4-7). Leave cluster 0 (cores 0-3) to the operating
system, Docker and, in a federated run, the RTI. Pin each process with `taskset` inside
the container, for example `taskset -c 4-7 ros2 launch ...`. Do not use a cpuset on the
container for this.

### Two boards

`brake_fusion` also runs on two boards as a federation, with a federate on each board.
Start the RTI and the federates on the boards as under
[Several hosts](../guides/federation.md#several-hosts).

## Compose services { #docker-compose-services }

`docker-compose.yml` defines the services. `dev`, `lint`, `docs` and `tracer` need no
flag. Every other service belongs to a profile:

```bash
docker compose --profile <name> run --rm <service>
```

| Profile | Use it to | Before you run it |
|---|---|---|
| `lf` | build the examples as generated programs and test them with a short run | `docker compose build dev`, then start `dev` once so the workspace is built. `test-binding`, `analyzer`, `reviz` and `soundness-check` read `packages/build` and `packages/install` |
| `federation` | run a system as [several processes](../guides/federation.md) with an RTI, the LF process that coordinates logical time between federates | `lf-build-federated` or `lf-build-federated-decentralized` before `lf-pubsub-federated`. The `rti` service before `lf-fed-publisher` and `lf-fed-subscriber` |

`docker compose --profile <name> config --services` lists the services of a profile.

| Service | Profile | What it does | Usage |
|---|---|---|---|
| `dev` | none | Interactive shell with the workspace mounted; builds the runtime and the default examples at its start | `docker compose run --rm dev` |
| `lint` | none | Runs `colcon test` (the lint checks) and exits | `docker compose run --rm lint` |
| `docs` | none | Serves this documentation with `mkdocs serve` | `docker compose up docs` |
| `tracer` | none | Starts an LTTng session that [records the events of every container](../guides/inspect.md#recording-a-trace) | `docker compose up tracer` |
| `lf-build` | `lf` | Runs `colcon lf` for each package you name (default `pubsub_example`) and smoke-tests the result | `docker compose --profile lf run --rm lf-build [PACKAGE...]` |
| `analyzer` | `lf` | `colcon lf-analyze --format all` over every package | `docker compose --profile lf run --rm analyzer` |
| `reviz` | `lf` | `colcon lf-analyze --viz-only --format all`: redraws the visualizations from existing `system.json` files | `docker compose --profile lf run --rm reviz` |
| `soundness-check` | `lf` | Analyzes, runs the system for a bounded time under tracing and [compares the traced topology with the model](../guides/inspect.md#soundness). Advisory (exit 0) unless `SOUNDNESS_STRICT=1` | `docker compose --profile lf run --rm soundness-check` |
| `test-binding` | `lf` | Builds `ros2_lf_binding` with `BUILD_TESTING=ON` and runs its gtests | `docker compose --profile lf run --rm test-binding` |
| `colcon-lf-test` | `lf` | Runs the `tools/colcon_lf` pytest suite in the dev container and tees its output to `output/colcon-lf-test.log` | `docker compose --profile lf run --rm colcon-lf-test` |
| `rti` | `federation` | The RTI as a daemon; start it before any federate | `docker compose --profile federation up -d rti` |
| `lf-build-federated` | `federation` | Builds `pubsub_example` as a 2-federate system with centralized coordination | `docker compose --profile federation run --rm lf-build-federated` |
| `lf-pubsub-federated` | `federation` | Runs that system; the launch file starts its own RTI. Needs `lf-build-federated` first | `docker compose --profile federation run --rm lf-pubsub-federated` |
| `lf-build-federated-decentralized` | `federation` | The same build with decentralized coordination from `federation.yaml` | `docker compose --profile federation run --rm lf-build-federated-decentralized` |
| `lf-pubsub-federated-decentralized` | `federation` | Runs the decentralized build for up to 30 s | `docker compose --profile federation run --rm lf-pubsub-federated-decentralized` |
| `lf-fed-publisher`, `lf-fed-subscriber` | `federation` | One federate each, for separate terminals; they connect to the `rti` service and run for `FED_TIMEOUT` seconds (default 60), then get SIGINT | `docker compose --profile federation run --rm lf-fed-publisher` |

All services share one base, the `x-common` YAML anchor in `docker-compose.yml`:

- The same Dockerfile build target, `deps`.
- The workspace mount `.:/workspace`. `/workspace` in the container is your checkout.
- The process list and the shared memory of the host (`pid: host`, `ipc: host`). One
  tracing session can therefore record every container.
- The network of the host (`network_mode: host`), for DDS discovery. Set
  `ROS_DOMAIN_ID` on the host to keep your nodes apart from other ROS 2 systems on the
  network.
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

### Build settings { #build-settings }

| Variable | Default | Effect |
|---|---|---|
| `ENTRYPOINT_PACKAGES` | `examples` | Which packages step 3 builds. `examples`: the selection under [What the first start builds](#what-the-first-start-builds). `all`: every package. A list such as `"pubsub_example my_robot"`: those packages and what they depend on |
| `ENTRYPOINT_FORCE_BUILD` | unset | `1` always builds |
| `ENTRYPOINT_SKIP_BUILD` | unset | `1` never builds |
| `ENTRYPOINT_FORCE_PIP` | unset | `1` installs the Python tools again |
| `ENTRYPOINT_PARALLEL_WORKERS` | `2` | `colcon build --parallel-workers` |
| `MAKEFLAGS` | `-j3` | Compiler jobs per package. A value set by the caller is kept |

`docker-compose.yml` passes `ENTRYPOINT_PARALLEL_WORKERS` and `MAKEFLAGS` to every
service that builds, with the defaults 2 and `-j3`. Every build, also in `lint` and the
`lf-build*` services, therefore runs at most 2 packages with 3 compiler jobs each and
prints both values when it starts. Set the two variables in the host shell or with
`-e`. The four other variables reach the container only with `-e`.

## The images { #the-images }

A release publishes one image for each build target of `docker/Dockerfile`, as
`ghcr.io/cps-rwth/rcllf:<version>-<target>`, for amd64 only:

| Tag | What it holds | Used for |
|---|---|---|
| `<version>-deps` | ROS 2 Jazzy, the Lingua Franca compiler `lfc`, the LF runtime with the rcllf patches, the RTI, the tracing tools, the linters, and the system packages that the example packages need | `dev` and every Compose service except `rti`. **This is the image to pull.** |
| `<version>-dev` | the same without the system packages that the example packages need | a base for an image of your own |
| `<version>-tracing` | ROS 2 Jazzy and the tracing tools, without `lfc` and the LF runtime | a base for an image of your own |
| `<version>-base` | ROS 2 Jazzy and the build tools | a base for an image of your own |
| `<version>-lf-rti` | the RTI alone | the `rti` service, which otherwise builds this target itself on first use |

`docker compose build dev` builds the `deps` target. Build another target with
`docker build`:

```bash
docker build -f docker/Dockerfile --target tracing -t rcllf:tracing .
```

### How the image is built { #how-the-image-is-built }

The Dockerfile is a multi-stage build. Four stages build on each other in a line, and
one stage branches off `base`:

```text
base -> tracing -> dev -> deps
base -> lf-rti
```

| Stage | From | Adds |
|---|---|---|
| `base` | `mcr.microsoft.com/devcontainers/base:ubuntu-24.04` | ROS 2 Jazzy (ros-base), colcon, rosdep, pip. The ROS 2 binaries come from one dated snapshot of the ROS apt repository, so a rebuild installs the same binaries |
| `tracing` | `base` | The LTTng tools, `ros-jazzy-tracetools`, `ros-jazzy-tracetools-trace` and `stress-ng`. The user `vscode` joins the group `tracing`, so tracing runs without root |
| `dev` | `tracing` | The ament lint and format tools, clang-format, cppcheck, uncrustify, flake8, pytest, `graphviz`, the `libclang` Python wheel, MkDocs, OpenJDK 21 with `lfc` v0.12.1, `actionlint`, the RTI binary, and the C runtime of `lfc` with the files under `third_party/patches` applied |
| `deps` | `dev` | The rosdep dependencies of all packages in `packages/src/`. Sets `USER vscode`. This stage is built again only when a `package.xml` file changes |
| `lf-rti` | `base` | The RTI, built from `third_party/reactor-c`. The `dev` and `deps` stages hold the RTI binary too, so a generated launch file can start an RTI itself |


The Dockerfile orders its layers from rarely changed to often changed. System packages
come first. The rosdep dependencies are a stage of their own, because they change with
the `package.xml` files. The source code is mounted when the container runs, in place
of a copy in the image, so a change to the source code never builds the image again.

### The check for the patched LF runtime { #the-check-for-the-patched-lf-runtime }

`lfc` compiles every generated program against the copy of the LF C runtime inside its
`lib/core-<version>.jar`. The image build applies the patches under
`third_party/patches/reactor-c/` to that copy. Each patch puts a marker string into
the compiled program, and rcllf marks a run as invalid when a marker is missing.

Three places check the `lfc` install and refuse a runtime without the patches, which
is an image older than the patches of the checkout:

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
