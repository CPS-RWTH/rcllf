#!/bin/bash
# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
# The sourced setup files exist only in the container (shellcheck cannot follow them).
# shellcheck disable=SC1091
#
# The docs-check job of ci.yml: run the marked docs pages with
# scripts/docs_check.py in this container, after scripts/ci/build_workspace.sh.
# Run from the repository root, as root, inside the dev image. Arguments go to
# scripts/docs_check.py (for example --pages getting-started/index.md).
set -eo pipefail

# The pages run in /workspace, where the dev container mounts the checkout. A CI
# container checks out elsewhere: link /workspace to it (an empty /workspace
# directory is replaced, anything else stops the job).
ws=$(pwd -P)
if [ "$(readlink -f /workspace 2>/dev/null)" != "$ws" ]; then
  if [ -d /workspace ] && [ ! -L /workspace ]; then
    rmdir /workspace
  fi
  ln -sfn "$ws" /workspace
fi

# `ros2 lf` comes from tools/ros2lf, which build_workspace.sh tools leaves out;
# install it as docker/entrypoint.sh does.
python3 -c "import ros2lf" 2>/dev/null \
  || pip install --break-system-packages --no-cache-dir --no-deps -e tools/ros2lf

source /opt/ros/jazzy/setup.bash
python3 scripts/docs_check.py "$@"
