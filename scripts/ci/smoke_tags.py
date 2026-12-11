#!/usr/bin/env python3
# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
"""Check the runtime-smoke groups of ci.yml: their `loads` tags and coverage.

A diff confined to tools/lf_eval/ runs only the runtime-smoke groups tagged
`loads: lf_eval` (scripts/ci/classify.sh, RCLLF_SMOKE_RUN in ci.yml). A group
whose tests load lf_eval without the tag would skip on exactly the diff that can
break it. This collects each entry's own `pytest -k` selection in
tools/colcon_lf/tests/runtime, follows the sibling modules and conftest files
those tests import, and compares the tools they import with the group's tag:

  - a group that loads lf_eval must carry that tag;
  - a tag must name a tool the group loads (a stale tag only costs time, but it
    hides the next missing one);
  - every tagged tool needs its term in RCLLF_SMOKE_RUN.

Coverage: every `runtime`-marked test is selected by some group, unless its file
is in RUN_IN_SHARDS (tests that need no built case; the colcon-lf shards run
them). A test no group selects is skipped everywhere: its case is never built.

Run from the repo root in the dev image (pytest collection imports the tests):
`scripts/ci/lint.sh smoke-tags`.
"""

import re
import subprocess
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[2]
RUNTIME = ROOT / "tools" / "colcon_lf" / "tests" / "runtime"
TOOLS = ("lf_eval",)
IMPORT_RE = re.compile(r"^\s*(?:from|import)\s+(" + "|".join(TOOLS) + r")\b", re.M)
SIBLING_RE = re.compile(r"^\s*from\s+\.(\w*)\s+import\s+([\w ,]+)", re.M)
# Runtime test files the colcon-lf shards run in full: they build nothing and
# call no rts.require_case.
RUN_IN_SHARDS = {"test_runtime_capture.py", "test_runtime_fault_hook_outcome.py"}


def groups(ci_text):
    """{group: (tags, [-k expressions])} of the runtime-smoke matrix, and the
    RCLLF_SMOKE_RUN expression."""
    job = yaml.safe_load(ci_text)["jobs"]["runtime-smoke"]
    out = {}
    for item in job["strategy"]["matrix"]["include"]:
        exprs = [e.split(":")[1] for e in item["entries"].strip().splitlines() if e.strip()]
        out[item["group"]] = (set(str(item.get("loads") or "").split()), exprs)
    return out, str((job.get("env") or {}).get("RCLLF_SMOKE_RUN", ""))


def imported_tools(files, read):
    """The tools of TOOLS that `files` (names in tests/runtime) import, following
    `from . import x` / `from .x import y` to sibling modules."""
    seen, todo, tools = set(), list(files), set()
    while todo:
        name = todo.pop()
        if name in seen:
            continue
        seen.add(name)
        text = read(name)
        if text is None:
            continue
        tools.update(IMPORT_RE.findall(text))
        for mod, names in SIBLING_RE.findall(text):
            if mod:
                todo.append(mod + ".py")
            else:
                todo.extend(n.split()[0] + ".py" for n in names.split(",") if n.strip())
    return tools


def problems(group_map, smoke_run, loads_of):
    """Messages for every tag that does not match what the group loads.
    `loads_of(group, exprs)` returns the tools the group's tests import."""
    out = []
    for group, (tags, exprs) in group_map.items():
        need = loads_of(group, exprs)
        for tool in sorted(need - tags):
            out.append(f"runtime-smoke group {group} loads {tool}: add `loads: {tool}` "
                       "to its matrix entry in .github/workflows/ci.yml")
        for tool in sorted(tags - need):
            out.append(f"runtime-smoke group {group} is tagged `loads: {tool}` but none "
                       "of its tests imports it: drop the tag")
    used = set().union(*(tags | loads_of(g, e) for g, (tags, e) in group_map.items()))
    for tool in sorted(used):
        if f"contains(matrix.loads, '{tool}')" not in smoke_run:
            out.append(f"RCLLF_SMOKE_RUN has no term for `loads: {tool}`: a {tool}-only "
                       "diff would skip those groups")
    return out


def unselected(all_nodes, selected, read):
    """Messages for the runtime tests that no group selects and that are not
    RUN_IN_SHARDS, and for a RUN_IN_SHARDS file that needs a built case."""
    out = []
    for node in sorted(all_nodes - selected):
        if node.split("::")[0] not in RUN_IN_SHARDS:
            out.append(f"runtime test {node} is selected by no runtime-smoke group, so it "
                       "skips everywhere: add an entry that builds its case and selects it")
    for name in sorted(RUN_IN_SHARDS):
        text = read(name)
        if text is None:
            out.append(f"RUN_IN_SHARDS names {name}, which does not exist")
        elif "require_case(" in text:
            out.append(f"RUN_IN_SHARDS names {name}, but it calls rts.require_case: "
                       "the shards skip it; select it in a runtime-smoke group")
    return out


def collected(expr=None):
    """`file::test` ids in tests/runtime that `pytest -m runtime [-k expr]` collects."""
    cmd = [sys.executable, "-m", "pytest", "tests/runtime", "--collect-only", "-q",
           "-m", "runtime", "-p", "no:cacheprovider"]
    if expr is not None:
        cmd += ["-k", expr]
    r = subprocess.run(cmd, cwd=RUNTIME.parents[1], capture_output=True, text=True)
    if r.returncode not in (0, 5):  # 5: nothing collected
        raise SystemExit(f"pytest collection of -k {expr!r} failed:\n{r.stdout}{r.stderr}")
    return {ln.strip().split("/", 2)[-1] for ln in r.stdout.splitlines() if "::" in ln}


def files_of(nodes):
    return {n.split("::")[0] for n in nodes}


def read_runtime(name):
    path = RUNTIME / name
    return path.read_text(encoding="utf-8") if path.is_file() else None


def main():
    group_map, smoke_run = groups((ROOT / ".github/workflows/ci.yml").read_text())
    conftests = ["conftest.py", "../conftest.py"]

    selected = set()

    def loads_of(group, exprs):
        nodes = set()
        for expr in exprs:
            nodes |= collected(expr)
        selected.update(nodes)
        return imported_tools(set(conftests) | files_of(nodes), read_runtime)

    cache = {}
    found = problems(group_map, smoke_run,
                     lambda g, e: cache.setdefault(g, loads_of(g, e)))
    found += unselected(collected(), selected, read_runtime)
    for g, (tags, _) in group_map.items():
        print(f"{g:28s} loads {sorted(cache[g]) or '-'}  tagged {sorted(tags) or '-'}")
    for msg in found:
        print(f"ERROR: {msg}", file=sys.stderr)
    return 1 if found else 0


if __name__ == "__main__":
    sys.exit(main())
