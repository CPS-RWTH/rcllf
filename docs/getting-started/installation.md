# Installation and Platforms

rcllf runs in a Docker container. Its status on each platform:

| Where | Status |
|---|---|
| x86_64 (amd64) Linux with Docker | Supported. Tested. |
| arm64, NVIDIA Jetson | Experimental. See [arm64 and NVIDIA Jetson](arm64-jetson.md). |
| A host with ROS 2 Jazzy and no Docker | Not supported. See [Without Docker](#without-docker). |
| macOS, Windows | Not tested. |

## Requirements

- **Git**, to clone the repository and its one submodule.
- **Docker 20.10 or later** with **Docker Compose v2 or later**. This is the
  `docker compose` command. The old `docker-compose` does not work.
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

## The images

A release publishes one image for each [build target](../reference/docker.md), as
`ghcr.io/cps-rwth/rcllf:<version>-<target>`, for amd64 only:

| Tag | What it holds | Used for |
|---|---|---|
| `<version>-deps` | ROS 2 Jazzy, the Lingua Franca compiler `lfc`, the LF runtime with the rcllf patches, the RTI, the tracing tools, the linters, and the system packages that the example packages need | `dev` and every Compose service except `rti`. **This is the image to pull.** |
| `<version>-dev` | the same without the system packages that the example packages need | a base for an image of your own |
| `<version>-tracing` | ROS 2 Jazzy and the tracing tools, without `lfc` and the LF runtime | a base for an image of your own |
| `<version>-base` | ROS 2 Jazzy and the build tools | a base for an image of your own |
| `<version>-lf-rti` | the RTI alone | the `rti` service, which otherwise builds this target itself on first use |

!!! warning "The name `:dev` means the `deps` target on your machine"

    Compose does not use a version tag. Every service that runs your code uses the
    one name `ghcr.io/cps-rwth/rcllf:dev`, and on your machine this name must hold the
    `deps` target.

    - Do not run `docker compose pull`. It fetches the published `dev` tag, which is
      another target.
    - Use the image of the release you checked out.
    - The name is one tag per Docker host. Two checkouts of different releases
      overwrite each other's image.

Build the image with `docker compose build dev`, or pull the release image and give it
the name Compose uses:

```bash
docker pull ghcr.io/cps-rwth/rcllf:<version>-deps
docker tag ghcr.io/cps-rwth/rcllf:<version>-deps ghcr.io/cps-rwth/rcllf:dev
```

## Clone and first start

Clone the repository and start the dev container with the commands of
[Quickstart step 1](index.md#1-start-the-container). `docker compose run --rm dev`
opens a shell in the container in `/workspace`, which is your checkout.

### What the first start builds

The first `docker compose run --rm dev` builds:

- the rcllf runtime,
- these examples and what they depend on: `pubsub_example`, `timer_example`,
  `service_example`, `lifecycle_example`, `fusion_example`, `brake_fusion` and
  `fanin_order_example`,
- the generated `lf_generated_*` packages that an earlier `colcon lf` left in the
  workspace.

Later starts build again only when a file under `packages/src`, `packages/lf-frame` or
`packages/lf-generated` changed.

To build another package, name it in `ENTRYPOINT_PACKAGES` and pass the variable with
`-e`:

```bash
docker compose run --rm -e ENTRYPOINT_PACKAGES="action_example" dev ros2 launch action_example bringup.launch.py
docker compose run --rm -e ENTRYPOINT_PACKAGES="system_bringup" dev
docker compose run --rm -e ENTRYPOINT_PACKAGES=all dev      # every package
```

- The `-e` is needed. Compose does not forward the variable from your shell.
- The start builds the named packages and the packages they depend on.
- A package that is not built fails at Run with `Package '<name>' not found`.
- The other variables of the container start are listed under
  [Environment Variables](../reference/environment-variables.md).

Your own packages go into `packages/src/`;
[Run rcllf on Your Workspace](../guides/bring-your-own-code.md) takes one through the
steps.

## Without Docker

rcllf is supported and tested only in the container. The image installs what
[How the image is built](../reference/docker.md#how-the-image-is-built) lists.

Two parts run on a host with Python 3 alone: the documentation site and the tests of
the trace tool `lf_eval`. Their commands are in
[CONTRIBUTING](https://github.com/CPS-RWTH/rcllf/blob/main/CONTRIBUTING.md).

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

## Related pages

- [arm64 and NVIDIA Jetson](arm64-jetson.md): build the image on an arm64 board.
- [Docker](../reference/docker.md): targets, services, profiles and the settings of
  the container start.
- [Troubleshooting](../reference/troubleshooting.md): errors at the first start.
