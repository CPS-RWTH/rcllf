#!/usr/bin/env python3
# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
#
# Split a pytest suite into N CI shards by measured test time.
#
# As a pytest plugin (`-p rcllf_shard`, with scripts/ci on PYTHONPATH) and
# RCLLF_SHARD=k/N set, it keeps only the tests of shard k. Every runner collects
# the same suite and runs the same deterministic assignment, longest test first
# onto the least loaded shard, so the N shards partition the suite. Test seconds
# come from RCLLF_SHARD_WEIGHTS (a JSON file: {"default_seconds": s,
# "seconds": {nodeid: s}}); a test missing from the file counts default_seconds.
# The split is by test, not by file: a single file can hold most of a suite's
# time.
#
# As a script it checks the partition: it collects the suite once whole and
# once per shard (collection only) and fails if any test is missing or in two
# shards.
#
#   python3 scripts/ci/rcllf_shard.py check N WEIGHTS [pytest args...]
#
# Run it from the suite's directory, with the same pytest args as the shards.

import heapq
import json
import os
import subprocess
import sys

ENV_SHARD = "RCLLF_SHARD"
ENV_WEIGHTS = "RCLLF_SHARD_WEIGHTS"


def parse_spec(spec):
    try:
        k, n = (int(part) for part in spec.split("/"))
    except ValueError:
        raise ValueError(f"{ENV_SHARD}={spec!r}: expected k/N") from None
    if not 1 <= k <= n:
        raise ValueError(f"{ENV_SHARD}={spec!r}: need 1 <= k <= N")
    return k, n


def load_weights(path):
    if not path:
        return 1.0, {}
    with open(path, encoding="utf-8") as f:
        data = json.load(f)
    return float(data.get("default_seconds", 1.0)), {
        k: float(v) for k, v in data.get("seconds", {}).items()
    }


def assign(nodeids, n, default, seconds):
    """Map each nodeid to a shard 1..n: longest first onto the least loaded shard.

    Ties break on the nodeid and the shard number, so every runner that collects
    the same suite gets the same answer.
    """
    order = sorted(nodeids, key=lambda t: (-seconds.get(t, default), t))
    heap = [(0.0, shard) for shard in range(1, n + 1)]
    out = {}
    for nodeid in order:
        load, shard = heapq.heappop(heap)
        out[nodeid] = shard
        heapq.heappush(heap, (load + seconds.get(nodeid, default), shard))
    return out


def pytest_collection_modifyitems(session, config, items):
    spec = os.environ.get(ENV_SHARD, "").strip()
    if not spec:
        return
    import pytest

    try:
        k, n = parse_spec(spec)
    except ValueError as e:
        raise pytest.UsageError(str(e))
    default, seconds = load_weights(os.environ.get(ENV_WEIGHTS, ""))
    shard_of = assign([item.nodeid for item in items], n, default, seconds)
    keep = [item for item in items if shard_of[item.nodeid] == k]
    drop = [item for item in items if shard_of[item.nodeid] != k]
    if drop:
        config.hook.pytest_deselected(items=drop)
        items[:] = keep
    est = sum(seconds.get(item.nodeid, default) for item in keep)
    config._rcllf_shard_note = f"rcllf shard {k}/{n}: {len(keep)} tests, about {est:.0f} s measured"


def pytest_report_collectionfinish(config, start_path, items):
    return getattr(config, "_rcllf_shard_note", None)


def _collect(pytest_args, spec, weights):
    env = dict(os.environ)
    env.pop(ENV_SHARD, None)
    if spec:
        env[ENV_SHARD] = spec
    env[ENV_WEIGHTS] = weights
    here = os.path.dirname(os.path.abspath(__file__))
    env["PYTHONPATH"] = here + (os.pathsep + env["PYTHONPATH"] if env.get("PYTHONPATH") else "")
    out = subprocess.run(
        [sys.executable, "-m", "pytest", "-p", "rcllf_shard", "--collect-only", "-q",
         "-p", "no:cacheprovider", *pytest_args],
        env=env, capture_output=True, text=True,
    )
    if out.returncode != 0:
        sys.stderr.write(out.stdout[-4000:] + out.stderr[-4000:])
        sys.exit(f"collection failed for shard {spec or 'all'} (rc={out.returncode})")
    return [line for line in out.stdout.splitlines() if "::" in line and not line.startswith(" ")]


def check(n, weights, pytest_args):
    full = _collect(pytest_args, None, weights)
    default, seconds = load_weights(weights)
    seen = {}
    for k in range(1, n + 1):
        ids = _collect(pytest_args, f"{k}/{n}", weights)
        est = sum(seconds.get(t, default) for t in ids)
        print(f"shard {k}/{n}: {len(ids)} tests, about {est:.0f} s measured")
        for nodeid in ids:
            seen.setdefault(nodeid, []).append(k)
    missing = [t for t in full if t not in seen]
    double = {t: s for t, s in seen.items() if len(s) > 1}
    extra = [t for t in seen if t not in set(full)]
    print(f"whole suite: {len(full)} tests; in a shard: {len(seen)}")
    for t in missing:
        print(f"MISSING {t}")
    for t, s in double.items():
        print(f"DOUBLE  {t} in shards {s}")
    for t in extra:
        print(f"EXTRA   {t}")
    return 1 if (missing or double or extra or not full) else 0


if __name__ == "__main__":
    if len(sys.argv) < 4 or sys.argv[1] != "check":
        sys.exit("usage: rcllf_shard.py check N WEIGHTS [pytest args...]")
    sys.exit(check(int(sys.argv[2]), os.path.abspath(sys.argv[3]), sys.argv[4:]))
