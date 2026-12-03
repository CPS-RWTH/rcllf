# arm64 and NVIDIA Jetson

On an arm64 board you build the rcllf image and the workspace on the board itself,
because a release publishes images for amd64 only. arm64 is experimental.

The image is the same Ubuntu 24.04 and ROS 2 Jazzy image as on x86_64. It uses the CPU
only, without CUDA and without an L4T base image. It was tested on this board:

| | |
|---|---|
| Board | NVIDIA Jetson Orin NX, 8 Cortex-A78AE cores in two clusters of 4 |
| System | JetPack 6, L4T R36.4.7, Ubuntu 22.04 host |
| Docker | 29 |

## Build the image on the board

Build on the board itself, without emulation and without a registry:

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

## Run with the Compose commands

Give the image the name Compose uses:

```bash
docker tag rcllf-arm64:deps ghcr.io/cps-rwth/rcllf:dev
```

Then follow the [Quickstart](index.md#1-start-the-container) from
`docker compose run --rm dev` on. The first start builds the default packages.

## Build the whole workspace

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

## Floating point

`brake_fusion` is built with the compiler flag `-ffp-contract=off`, so its nodes give
the same numbers on arm64 and on x86_64.
Build your own packages with this flag when you need the same numbers on both. Without
it, GCC on arm64 joins `a * b + c` into one instruction that rounds once, and an x86_64
build rounds twice.

## Pin the processes for measurements

The two core clusters of the Orin NX share no L3 cache. For a timing measurement, run
the application on cluster 1 (cores 4-7). Leave cluster 0 (cores 0-3) to the operating
system, Docker and, in a federated run, the RTI. Pin each process with `taskset` inside
the container, for example `taskset -c 4-7 ros2 launch ...`. Do not use a cpuset on the
container for this.

## Two boards

`brake_fusion` also runs on two boards as a federation, with a federate on each board.
Start the RTI and the federates on the boards as under
[Several hosts](../features/federation.md#several-hosts).

## Related pages

- [Installation and Platforms](installation.md): requirements and images on x86_64.
- [Docker](../reference/docker.md): the build targets and the settings of the
  container start.
