#!/bin/bash
# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
#
# The steps of the CI `docs` job, one subcommand per step. CI and
# the local gate run these same commands. Run from the repository
# root with a Python where pip may install (CI: actions/setup-python).
#
#   install       MkDocs and its theme, pinned in requirements-docs.txt (shared
#                 with docker/Dockerfile, so a new release cannot break --strict)
#   build         mkdocs build --strict
#   punctuation   no em or en dashes in prose (CONTRIBUTING.md)
#   pinned        the colcon_lf tests that pin docs sentences (host Python, ~1 s)
#   markers       the doccheck markers of the docs pages parse (scripts/docs_check.py --lint)
#   scripts       no two packages build a library of the same name, and
#                 the scripts/tests suite
set -eo pipefail
extra_jobs=""

case "${1:-}" in
  install)
    pip install -r requirements-docs.txt
    ;;
  build)
    mkdocs build --strict
    ;;
  punctuation)
    python3 scripts/check_punctuation.py
    ;;
  pinned)
    pip install pytest
    cd tools/colcon_lf
    PYTHONPATH=. python3 -m pytest -q -p no:cacheprovider \
      tests/features/test_sync_tf2_claims.py \
      tests/features/test_diagnostic_codes_doc.py \
      tests/features/test_docs_table.py
    ;;
  markers)
    # The doccheck markers of the docs pages parse; runs nothing.
    python3 scripts/docs_check.py --lint
    ;;
  scripts)
    python3 scripts/check_library_names.py
    python3 -m pytest -q scripts/tests
    ;;
  *)
    echo "usage: $0 install | build | punctuation | pinned | markers${extra_jobs} | scripts" >&2
    exit 2
    ;;
esac
