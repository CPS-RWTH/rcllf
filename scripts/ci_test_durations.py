#!/usr/bin/env python3
# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
#
# Regenerate tools/colcon_lf/tests/ci_test_durations.json, the per-test weights
# the CI shard assignment uses (tools/colcon_lf/tests/conftest.py).
# Input: colcon_lf pytest logs written with --durations=0 (the colcon-lf-shard-*.log
# files in the CI test-results artifacts). Setup, call and teardown times of one
# test are summed; tests under 1 s are left out (they weigh the default). The
# "@<group>" suffix pytest-xdist appends to node IDs under --dist loadgroup is cut.
#
# Usage: scripts/ci_test_durations.py LOG [LOG...] > tools/colcon_lf/tests/ci_test_durations.json

import json
import re
import sys

_LINE = re.compile(r"^(\d+(?:\.\d+)?)s (?:setup|call|teardown)\s+(\S+)")


def main(paths):
    totals = {}
    for path in paths:
        with open(path, errors="replace") as f:
            for line in f:
                m = _LINE.match(line.strip())
                if m:
                    nodeid = m.group(2).rsplit("@", 1)[0] if "::" in m.group(2) else m.group(2)
                    totals[nodeid] = totals.get(nodeid, 0.0) + float(m.group(1))
    kept = {k: round(v, 1) for k, v in sorted(totals.items()) if v >= 1.0}
    json.dump(kept, sys.stdout, indent=1)
    sys.stdout.write("\n")
    return 0 if kept else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
