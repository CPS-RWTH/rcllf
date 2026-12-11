#!/usr/bin/env python3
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
"""Record the `fanin_gg` semantic golden from a real traced run.

Run inside the dev container after `colcon lf --package fanin_order_example`
built and installed the generated G-G package (its executable embeds the
static manifest hash, so rebuild after any generator change):

    python3 scripts/record_fanin_golden.py <run_root> [golden_dir] [deliveries] [settle_s]

Traces the one-process G-G run under a private lttng-sessiond with the
runtime suite's `traced_launch`, stops it by SIGINT once the subscriber logged
*deliveries* (default 10) `gg_rx` lines, dumps the rcllf events with
`lf_eval.semantic.reader.dump_jsonl` and copies the three golden files.
"""

import json
import os
import shutil
import signal
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "tools" / "colcon_lf"), str(ROOT / "tools" / "lf_eval")]

from lf_eval.semantic.reader import dump_jsonl, load_jsonl, read_ctf  # noqa: E402
from tests.runtime import runtime_support as rts  # noqa: E402
from tests.runtime.semantic_session import daemon, traced_launch  # noqa: E402


def main(argv: list[str]) -> int:
    run_root = Path(argv[1])
    golden = Path(argv[2]) if len(argv) > 2 else ROOT / "tools/lf_eval/tests/semantic/golden/fanin_gg"
    n = int(argv[3]) if len(argv) > 3 else 10
    settle = float(argv[4]) if len(argv) > 4 else 0.5
    case = rts.RuntimeCase(source_pkg="fanin_order_example", launch_stem="gg",
                           gen_pkg="lf_generated_fanin_order_example_gg",
                           launch_file="lf_gg.launch.py")
    env = {"ROS_DOMAIN_ID": os.environ.get("ROS_DOMAIN_ID", "77"),
           "SYSTEM_JSON": str(ROOT / "packages/lf-analysis/fanin_order_example/gg/system.json")}
    shutil.rmtree(run_root / "fanin_gg", ignore_errors=True)
    with daemon() as d:
        run = traced_launch(d, case, run_root / "fanin_gg", secs=settle, env=env,
                            kill=signal.SIGINT, until=lambda log: log.count("gg_rx ") >= n,
                            until_timeout_s=30.0)
    events, stats = read_ctf(run.run_dir / "tracing")
    dump_jsonl(events, stats, run.run_dir / "semantic_events.jsonl")
    reloaded, restats = load_jsonl(run.run_dir / "semantic_events.jsonl")
    assert reloaded == events and restats == stats, "the JSONL dump must load identically"
    golden.mkdir(parents=True, exist_ok=True)
    for f in ("semantic_events.jsonl", "trace_manifest.json", "rcllf_trace_manifest.json"):
        shutil.copy2(run.run_dir / f, golden / f)
    print(json.dumps({"returncode": run.returncode, "killed": run.killed, "events": len(events),
                      "gg_rx": run.log.count("gg_rx "), "names": sorted({e.name for e in events})}))
    return 0 if run.log.count("gg_rx ") >= n else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv))
