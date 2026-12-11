#!/bin/bash
# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
#
# Local CI gate: run the test jobs of .github/workflows/ci.yml in the
# dev image, one container per job entry, before a push. See CONTRIBUTING.md,
# "Running CI locally", and scripts/ci/local_ci.py --help.
#
#   scripts/local_ci.sh [--base <ref>] [--jobs a,b,...] [--list]
exec python3 "$(dirname "$0")/ci/local_ci.py" "$@"
