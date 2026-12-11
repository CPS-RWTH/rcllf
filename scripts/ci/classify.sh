#!/bin/bash
# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
#
# Classify a list of changed files (one path per line on stdin) into the CI
# job groups. Called by ci.yml's `changes` job; scripts/ci/local_ci.py uses it
# to pick the same jobs. Prints the paths to stderr, then one line per output
# on stdout:
#
#   code=true|false      the code jobs (lint, colcon-lf, runtime-smoke, binding-release)
#   full=true|false      a code path outside tools/lf_eval/: every code job and every
#                        runtime-smoke group
#   lf_eval=true|false   a code path under tools/lf_eval/: colcon-lf and the
#                        runtime-smoke groups tagged `loads: lf_eval` run too
#   doccheck=true|false  the docs command check: code, mkdocs.yml, or a docs page
#                        that carries `<!-- doccheck page` (scripts/docs_check.py)
#   image=true|false     the image job: any job that runs in the CI image
#
# Text paths (no code job): docs/, markdown, mkdocs.yml, requirements-docs.txt,
# CITATION.cff and LICENSE. The support matrix page is code: the lint job checks
# it against the feature registry. Any other path is code (fail closed).
#
# The areas narrow only the code jobs and fail closed: nothing else in the code
# jobs loads lf_eval, except the colcon_lf runtime tests that import it (the
# groups tagged in ci.yml; the lint job checks the tags). Every other code path
# is `full`.
set -eo pipefail
cd "$(dirname "$0")/../.."

changed=$(cat)

is_text() {
  case "$1" in
    docs/guarantees/support-matrix.md) return 1 ;;
    docs/*|*.md) return 0 ;;
    mkdocs.yml|requirements-docs.txt|CITATION.cff|LICENSE) return 0 ;;
    *) return 1 ;;
  esac
}

code=false
full=false
lf_eval=false
release_code=false
while IFS= read -r f; do
  [ -z "$f" ] && continue
  echo "$f" >&2
  case "$f" in
    *) is_text "$f" && continue ;;
  esac
  case "$f" in
    tools/lf_eval/*) code=true; lf_eval=true ;;
    *) code=true; full=true ;;
  esac
done <<< "$changed"

# A marked page is read from the checked-out tree: a deleted page changes mkdocs.yml.
doccheck=$code
while IFS= read -r f; do
  case "$f" in
    mkdocs.yml) doccheck=true ;;
    docs/*.md) [ -f "$f" ] && grep -q '<!-- doccheck page' "$f" && doccheck=true ;;
  esac
done <<< "$changed"
image=$doccheck

echo "code=$code"
echo "full=$full"
echo "lf_eval=$lf_eval"
echo "doccheck=$doccheck"
echo "image=$image"
