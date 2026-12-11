#!/usr/bin/env bash
# Copyright 2026 rcllf Contributors
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
#
# Record the semantic-trace goldens from real traced runs.
# Run inside the dev container after `colcon build` and
# `bash docker/lf_build.sh correspondence_fixture`:
#   bash scripts/record_semantic_golden.sh [pytest -k expression]
# Each run's semantic_events.jsonl (dumped from the recorded CTF by
# lf_eval.semantic.reader) and both manifests land in
# tools/lf_eval/tests/semantic/golden/<case>/.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
export RCLLF_RUN_SEMANTIC_TRACE=1
export RCLLF_SEMANTIC_GOLDEN_DIR="$ROOT/tools/lf_eval/tests/semantic/golden"
mkdir -p "$RCLLF_SEMANTIC_GOLDEN_DIR"
cd "$ROOT/tools/colcon_lf"
python3 -m pytest tests/runtime/test_runtime_semantic_trace.py -v -m runtime -k "${1:-many or fanout or dropped_publication_seq or skipped_run_end or publication_event_disabled or w3_missing}"
