#!/usr/bin/env python3
# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
"""Local CI gate: run the test jobs of CI on this machine before a push.

The gate reads .github/workflows/ci.yml (and the build-workspace action) of the
commit under test and runs every step of the test jobs CI would run for the diff
(scripts/ci/classify.sh, as CI's `changes` job; --all runs every job), matrix entry
by matrix entry, in the dev image that CI's `image` job would pick, one container per job
entry. It runs the steps' own `run:` text, so it cannot drift from CI. It only
emulates the `uses:` steps it knows (KNOWN_USES); scripts/tests/test_local_ci.py
fails on any other, on an unknown `if:` form, on a job it neither runs nor
names in NOT_GATED, and on a test command written into a workflow instead of
into scripts/ci/.

Entry point: scripts/local_ci.sh (CONTRIBUTING.md, "Running CI locally").
"""

import argparse
import fcntl
import itertools
import json
import os
import re
import secrets
import shlex
import shutil
import signal
import subprocess
import sys
import time
from dataclasses import dataclass, field

CI_WORKFLOW = ".github/workflows/ci.yml"

# Jobs of ci.yml the gate does not run, and why.
NOT_GATED = {
    "changes": "classifies the diff; the gate runs scripts/ci/classify.sh (--all: every job)",
    "image": "the gate runs its key step on the host and uses or builds the same image",
    "build-and-test": "aggregates the job results; the gate's table and exit code do that",
}

# How the gate handles each `uses:` step (the part before '@').
KNOWN_USES = {
    "actions/checkout": "checkout",  # host: a depth-1 tree of the commit, submodules per `with`
    "./.github/actions/build-workspace": "composite",  # its run steps, inline
    "actions/cache/restore": "skip",  # a shared host ccache directory instead
    "actions/cache/save": "skip",
    "actions/upload-artifact": "skip",  # logs stay in output/experiments/local-ci/
    "actions/setup-python": "setup-python",  # the image's Python, pip allowed
}

# Inline `run:` lines a gated job may hold besides calls into scripts/ci/: not
# tests, infrastructure only. Anything else belongs in a scripts/ci/ script.
ALLOWED_INLINE = (
    re.compile(r'^git config --global --add safe\.directory "\$GITHUB_WORKSPACE"$'),
    re.compile(r"^docker/ros-apt/check-pins\.sh$"),
    re.compile(r'^echo "[^"`$]*(\$[A-Z_]+[^"`$]*)*"$'),  # reproduce hints
)

WORKSPACE = "/workspace"
STATUS_FUNCS = ("always", "success", "failure", "cancelled")


class GateError(Exception):
    """A workflow construct the gate cannot run as CI does."""


# --------------------------------------------------------------------------
# GitHub expressions: the subset the workflows use.

_TOKEN = re.compile(r"""
    \s*(?:
      (?P<str>'(?:[^']|'')*')
    | (?P<num>-?\d+(?:\.\d+)?)
    | (?P<op>==|!=|&&|\|\||!|\(|\)|,)
    | (?P<id>[A-Za-z_][A-Za-z0-9_\-]*(?:\.[A-Za-z_][A-Za-z0-9_\-]*)*)
    )""", re.X)


def _tokens(text):
    pos, out = 0, []
    text = text.strip()
    while pos < len(text):
        m = _TOKEN.match(text, pos)
        if not m or m.end() == pos:
            raise GateError(f"cannot parse expression {text!r} at {text[pos:]!r}")
        pos = m.end()
        kind = m.lastgroup
        val = m.group(kind)
        if kind == "str":
            val = val[1:-1].replace("''", "'")
        elif kind == "num":
            val = float(val) if "." in val else int(val)
        out.append((kind, val))
    return out


def _truthy(v):
    return v not in (None, False, 0, "", 0.0)


def _num(v):
    if isinstance(v, bool):
        return int(v)
    if isinstance(v, (int, float)):
        return v
    if v is None or v == "":
        return 0
    try:
        return float(v)
    except (TypeError, ValueError):
        return float("nan")


def _eq(a, b):
    if type(a) is type(b) or (isinstance(a, str) and isinstance(b, str)):
        if isinstance(a, str):
            return a.lower() == b.lower()
        return a == b
    return _num(a) == _num(b)


class Expr:
    """Evaluate one GitHub expression against a context dict.

    `status` is the job status the status functions see: 'success' or 'failure'.
    """

    def __init__(self, text, ctx, status="success"):
        self.toks = _tokens(text)
        self.i = 0
        self.ctx = ctx
        self.status = status
        self.text = text

    def value(self):
        v = self._or()
        if self.i != len(self.toks):
            raise GateError(f"trailing tokens in {self.text!r}")
        return v

    def _peek(self):
        return self.toks[self.i] if self.i < len(self.toks) else (None, None)

    def _take(self, val=None):
        tok = self._peek()
        if val is not None and tok[1] != val:
            raise GateError(f"expected {val!r} in {self.text!r}")
        self.i += 1
        return tok

    def _or(self):
        v = self._and()
        while self._peek() == ("op", "||"):
            self._take()
            r = self._and()
            v = v if _truthy(v) else r
        return v

    def _and(self):
        v = self._cmp()
        while self._peek() == ("op", "&&"):
            self._take()
            r = self._cmp()
            v = r if _truthy(v) else v
        return v

    def _cmp(self):
        v = self._unary()
        while self._peek() in (("op", "=="), ("op", "!=")):
            op = self._take()[1]
            r = self._unary()
            v = _eq(v, r) if op == "==" else not _eq(v, r)
        return v

    def _unary(self):
        if self._peek() == ("op", "!"):
            self._take()
            return not _truthy(self._unary())
        return self._atom()

    def _atom(self):
        kind, val = self._take()
        if kind in ("str", "num"):
            return val
        if (kind, val) == ("op", "("):
            v = self._or()
            self._take(")")
            return v
        if kind != "id":
            raise GateError(f"unexpected {val!r} in {self.text!r}")
        if val in ("true", "false"):
            return val == "true"
        if val == "null":
            return None
        if self._peek() == ("op", "("):
            self._take()
            args = []
            while self._peek() != ("op", ")"):
                args.append(self._or())
                if self._peek() == ("op", ","):
                    self._take()
            self._take(")")
            return self._call(val, args)
        return self._lookup(val)

    def _call(self, name, args):
        if name == "always":
            return True
        if name == "success":
            return self.status == "success"
        if name == "failure":
            return self.status == "failure"
        if name == "cancelled":
            return False
        s = [str(a).lower() for a in args]
        if name == "startsWith":
            return s[0].startswith(s[1])
        if name == "endsWith":
            return s[0].endswith(s[1])
        if name == "contains":
            return s[1] in s[0]
        raise GateError(f"function {name}() is not supported by the local gate")

    def _lookup(self, path):
        head, *rest = path.split(".")
        if head not in self.ctx:
            raise GateError(f"context {head!r} ({path}) is not available to the local gate")
        v = self.ctx[head]
        for part in rest:
            if not isinstance(v, dict):
                return None
            v = v.get(part)
        return v


def evaluate(text, ctx, status="success"):
    text = text.strip()
    if text.startswith("${{") and text.endswith("}}"):
        text = text[3:-2]
    return Expr(text, ctx, status).value()


def _render(v):
    if v is None:
        return ""
    if isinstance(v, bool):
        return "true" if v else "false"
    return str(v)


def interpolate(text, ctx):
    """Replace every ${{ expr }} in a string, as the runner does before a step runs."""
    if not isinstance(text, str):
        return _render(text)
    return re.sub(r"\$\{\{(.*?)\}\}", lambda m: _render(evaluate(m.group(1), ctx)), text,
                  flags=re.S)


def step_conditions(cond, ctx):
    """(runs after success, runs after a failure) for a step's `if:`."""
    if cond is None or cond == "":
        return True, False
    if isinstance(cond, bool):  # YAML `if: false`
        return cond, False
    text = str(cond).strip()
    if text.startswith("${{") and text.endswith("}}"):
        text = text[3:-2]
    has_status = any(re.search(rf"\b{f}\s*\(", text) for f in STATUS_FUNCS)
    ok = _truthy(evaluate(text, ctx, "success"))
    bad = _truthy(evaluate(text, ctx, "failure"))
    if not has_status:  # implicit success() &&
        bad = False
    return ok, bad


# --------------------------------------------------------------------------
# Plan: workflow jobs -> gate jobs with their steps.

@dataclass
class Step:
    name: str
    script: str
    shell: str  # 'bash' | 'sh' | 'bash-default'
    env: dict
    workdir: str
    run_if_ok: bool
    run_if_failed: bool
    continue_on_error: bool = False
    origin: str = ""  # workflow/job or action the step came from


@dataclass
class GateJob:
    id: str
    workflow_job: str
    matrix: dict
    submodules: str  # '' | 'true' | 'recursive'
    timeout_minutes: int
    container_job: bool
    steps: list = field(default_factory=list)
    setup_python: bool = False
    docker_options: list = field(default_factory=list)  # from container.options
    job_if: str = ""  # the workflow job's `if:`, evaluated against the classifier outputs


# The `container.options` the gate passes on to `docker run`. The traced runtime
# tests need a /dev/shm larger than Docker's 64 MB for the LTTng UST buffers
# (the semantic-trace group); every other option stops the plan.
CONTAINER_OPTIONS = ("--shm-size",)


def container_options(text):
    """`docker run` arguments of a job's container.options, None if unsupported."""
    if not text:
        return []
    words, out = shlex.split(str(text)), []
    while words:
        flag, eq, value = words.pop(0).partition("=")
        if flag not in CONTAINER_OPTIONS:
            return None
        if not eq:
            value = words.pop(0) if words else ""
        # A missing or flag-shaped value ("--shm-size --privileged") would
        # smuggle the next option into docker run.
        if not value or value.startswith("-"):
            return None
        out += [flag, value]
    return out


def expand_matrix(strategy):
    matrix = (strategy or {}).get("matrix")
    if not matrix:
        return [{}]
    if isinstance(matrix, str):
        raise GateError(f"matrix expression {matrix!r} is not supported")
    if "exclude" in matrix:
        raise GateError("matrix exclude is not supported by the local gate")
    dims = {k: v for k, v in matrix.items() if k != "include"}
    combos = [dict(zip(dims, vals)) for vals in itertools.product(*dims.values())] if dims else []
    for inc in matrix.get("include", []) or []:
        matched = False
        for c in combos:
            if all(c.get(k) == v for k, v in inc.items() if k in dims):
                if any(k in dims for k in inc):
                    c.update({k: v for k, v in inc.items() if k not in dims})
                    matched = True
        if not matched:
            combos.append(dict(inc))
    return combos or [{}]


def gate_job_id(job_name, combo):
    if not combo:
        return job_name
    for key in ("shard", "part", "group"):
        if key in combo:
            return f"{job_name}-{combo[key]}"
    simple = [str(v) for v in combo.values() if isinstance(v, (str, int)) and "\n" not in str(v)]
    return "-".join([job_name] + simple)


def _shell_of(step, container_job):
    sh = step.get("shell")
    if sh is None:
        return "sh" if container_job else "bash-default"
    if sh == "bash":
        return "bash"
    if sh == "sh":
        return "sh"
    raise GateError(f"shell {sh!r} is not supported by the local gate")


def _base_ctx(matrix, env, sha, outputs=None):
    return {
        "matrix": matrix,
        "needs": {"changes": {"outputs": dict(outputs or {})}},
        "github": {"workspace": WORKSPACE, "event_name": "push", "ref_name": "local-ci",
                   "sha": sha, "actor": "local", "repository": "local/rcllf"},
        "runner": {"os": "Linux", "temp": "/tmp"},
        "env": env,
        "secrets": {},
    }


def _eval_env(mapping, ctx):
    return {str(k): interpolate(v, ctx) for k, v in (mapping or {}).items()}


def _composite_steps(action, with_, ctx, container_job, origin, base_env):
    inputs = {k: (v or {}).get("default", "") for k, v in (action.get("inputs") or {}).items()}
    inputs.update({k: interpolate(v, ctx) for k, v in (with_ or {}).items()})
    actx = dict(ctx, inputs=inputs)
    runs = action.get("runs") or {}
    if runs.get("using") != "composite":
        raise GateError(f"{origin}: only composite local actions are supported")
    out = []
    for st in runs.get("steps") or []:
        if "uses" in st:
            kind = KNOWN_USES.get(st["uses"].split("@")[0])
            if kind != "skip":
                raise GateError(f"{origin}: uses {st['uses']} is not known to the local gate")
            step_conditions(st.get("if"), actx)  # validates the expression
            continue
        ok, bad = step_conditions(st.get("if"), actx)
        # The job env and the calling step's env reach the action's steps.
        env = dict(base_env, **_eval_env(st.get("env"), actx))
        out.append(Step(name=interpolate(st.get("name", "run"), actx),
                        script=interpolate(st["run"], actx),
                        shell=_shell_of(st, container_job), env=env,
                        workdir=interpolate(st.get("working-directory", WORKSPACE), actx),
                        run_if_ok=ok, run_if_failed=bad,
                        continue_on_error=bool(st.get("continue-on-error")), origin=origin))
    return out


def plan_workflow(read, path, sha="0" * 40, skip=None, outputs=None):
    """Gate jobs of one workflow. `read(relpath)` returns a file of the commit.

    `outputs` are the `changes` job's outputs the steps see (a runtime-smoke
    group skips its steps when the diff does not need it); None plans the run
    with every output of the workflow's `changes` job 'true', as --all runs it."""
    import yaml
    wf = yaml.safe_load(read(path))
    if outputs is None:
        declared = ((wf.get("jobs") or {}).get("changes") or {}).get("outputs") or {}
        outputs = {k: "true" for k in declared}
    if (wf.get("defaults") or {}).get("run"):
        raise GateError(f"{path}: defaults.run is not supported by the local gate")
    jobs = []
    for name, job in (wf.get("jobs") or {}).items():
        if skip and name in skip:
            continue
        if (job.get("defaults") or {}).get("run"):
            raise GateError(f"{path} {name}: defaults.run is not supported")
        container_job = bool(job.get("container"))
        container = job.get("container") if isinstance(job.get("container"), dict) else {}
        extra = set(container) - {"image", "credentials", "options"}
        docker_options = container_options(container.get("options"))
        if docker_options is None:
            extra.add("options")
        if extra or job.get("services"):
            raise GateError(f"{path} {name}: container {sorted(extra)} / services are not "
                            "supported by the local gate")
        for combo in expand_matrix(job.get("strategy")):
            gid = gate_job_id(name, combo)
            ctx = _base_ctx(combo, {}, sha, outputs)
            wenv = _eval_env(wf.get("env"), ctx)
            ctx["env"] = dict(wenv)
            jenv = dict(wenv, **_eval_env(job.get("env"), ctx))
            ctx["env"] = jenv
            gj = GateJob(id=gid, workflow_job=name, matrix=combo, submodules="",
                         timeout_minutes=int(job.get("timeout-minutes", 360)),
                         container_job=container_job, docker_options=docker_options or [],
                         job_if=str(job.get("if") or ""))
            for st in job.get("steps") or []:
                origin = f"{path} {name}"
                if "uses" in st:
                    uses = st["uses"].split("@")[0]
                    kind = KNOWN_USES.get(uses)
                    if kind is None:
                        raise GateError(f"{origin}: uses {st['uses']} is not known to the "
                                        "local gate")
                    call_ok, call_bad = step_conditions(st.get("if"), ctx)
                    if kind in ("checkout", "setup-python", "composite") and call_bad:
                        raise GateError(f"{origin}: a status function in the `if:` of "
                                        f"{st['uses']} is not supported by the local gate")
                    if kind in ("checkout", "setup-python") and not call_ok:
                        raise GateError(f"{origin}: a condition that skips {st['uses']} "
                                        "is not supported by the local gate")
                    with_ = st.get("with") or {}
                    if kind == "checkout":
                        sub = str(with_.get("submodules", "")).lower()
                        gj.submodules = "" if sub in ("", "false") else sub
                    elif kind == "setup-python":
                        gj.setup_python = True
                    elif kind == "composite":
                        action = yaml.safe_load(read(uses[2:] + "/action.yml"))
                        call_env = dict(jenv, **_eval_env(st.get("env"), ctx))
                        inner = _composite_steps(action, with_, ctx, container_job,
                                                 f"{origin} -> {uses}", call_env)
                        # A skipped call skips every step of the action.
                        # (call_bad is False here: status functions are refused above,
                        # so after a failure GitHub skips the whole call.)
                        for s in inner:
                            s.run_if_ok = s.run_if_ok and call_ok
                            s.run_if_failed = s.run_if_failed and call_bad
                        gj.steps.extend(inner)
                    continue
                if "run" not in st:
                    raise GateError(f"{origin}: step without run or uses")
                ok, bad = step_conditions(st.get("if"), ctx)
                env = dict(jenv, **_eval_env(st.get("env"), ctx))
                gj.steps.append(Step(
                    name=interpolate(st.get("name", "run"), ctx), script=interpolate(st["run"], ctx),
                    shell=_shell_of(st, container_job), env=env,
                    workdir=interpolate(st.get("working-directory", WORKSPACE), ctx),
                    run_if_ok=ok, run_if_failed=bad,
                    continue_on_error=bool(st.get("continue-on-error")), origin=origin))
            # Step env above holds the job env too; keep only the merged one.
            jobs.append(gj)
    return jobs


def plan(read, sha="0" * 40, outputs=None):
    return plan_workflow(read, CI_WORKFLOW, sha, skip=set(NOT_GATED), outputs=outputs)


# --------------------------------------------------------------------------
# Drift checks (also run by scripts/tests/test_local_ci.py).

def run_lines(script):
    out = []
    for line in script.replace("\\\n", " ").splitlines():
        line = line.strip()
        if line and not line.startswith("#"):
            out.append(line)
    return out


def inline_violations(read):
    """Workflow lines in gated jobs that are neither scripts/ci/ calls nor allowed infra."""
    import yaml
    bad = []
    for path, skip in [(CI_WORKFLOW, set(NOT_GATED))]:
        wf = yaml.safe_load(read(path))
        for name, job in (wf.get("jobs") or {}).items():
            if name in skip:
                continue
            steps = list(job.get("steps") or [])
            for st in job.get("steps") or []:
                uses = str(st.get("uses", "")).split("@")[0]
                if uses.startswith("./"):
                    action = yaml.safe_load(read(uses[2:] + "/action.yml"))
                    steps.extend(action.get("runs", {}).get("steps") or [])
            for st in steps:
                if "run" not in st:
                    continue
                if "${{" in st["run"]:
                    bad.append(f"{path} {name} '{st.get('name')}': ${{{{ }}}} in run text "
                               "(pass it through env:)")
                for line in run_lines(st["run"]):
                    if line.startswith("scripts/ci/"):
                        continue
                    if any(p.match(line) for p in ALLOWED_INLINE):
                        continue
                    bad.append(f"{path} {name} '{st.get('name')}': {line}")
    return bad


def unknown_jobs(read):
    """ci.yml jobs the gate neither runs nor explains."""
    import yaml
    out = []
    ci = yaml.safe_load(read(CI_WORKFLOW))
    gated = {j.workflow_job for j in plan(read)}
    for name in ci.get("jobs") or {}:
        if name not in gated and name not in NOT_GATED:
            out.append(f"{CI_WORKFLOW} job {name}")
    return out


# --------------------------------------------------------------------------
# Logs: test counts and failure lines.

_PYTEST_SUMMARY = re.compile(r"(?:^|=+ |\s)((?:\d+ \w+(?:, )?)+) in [\d.]+s(?: \(.*\))?\s*=*\s*$")
_PAIR = re.compile(r"(\d+) (passed|failed|skipped|errors?|xfailed|xpassed|deselected)")
_COLCON_SUMMARY = re.compile(
    r"^Summary: (\d+) tests?, (\d+) errors?, (\d+) failures?, (\d+) skipped")
_STEP = re.compile(r"^##\[localci\] step (\d+)")
_FAIL_LINE = re.compile(
    r"^(FAILED |ERROR )|##\[localci\] step \d+ FAILED|^- \S+ \S+ \(|"
    r"\d+ tests?, \d+ errors?, [1-9]\d* failures?|[1-9]\d* errors?, \d+ failures?, \d+ skipped|"
    r"exit(?:ed)? (?:with )?(?:code |status )?[1-9]|worker_lag_exceeded|^E\s{3}|::error::")


def count_tests(step_lines):
    """Sum the test counts of a job from [(step key, line), ...].

    A step with a colcon `Summary:` line counts that line only (the ament pytest
    summaries it printed are the same tests); other steps sum their pytest
    summary lines.
    """
    by_step = {}
    for key, line in step_lines:
        by_step.setdefault(key, []).append(line)
    tot = {"passed": 0, "failed": 0, "skipped": 0, "errors": 0}
    for lines in by_step.values():
        colcon = [m for m in (_COLCON_SUMMARY.match(ln.strip()) for ln in lines) if m]
        if colcon:
            n, e, f, s = (int(x) for x in colcon[-1].groups())
            tot["passed"] += n - e - f - s
            tot["errors"] += e
            tot["failed"] += f
            tot["skipped"] += s
            continue
        for ln in lines:
            m = _PYTEST_SUMMARY.search(ln.strip())
            if not m:
                continue
            for num, kind in _PAIR.findall(m.group(1)):
                kind = "errors" if kind.startswith("error") else kind
                if kind in tot:
                    tot[kind] += int(num)
    return tot


def local_log_steps(path):
    """A gate log -> [(step key, line), ...], without the driver's closing summary.

    The driver prints GITHUB_STEP_SUMMARY at the end; CI's log does not show it,
    and a job that writes its test lines there too would count them twice.
    """
    key, out = "0", []
    with open(path, encoding="utf-8", errors="replace") as f:
        for line in f:
            if line.startswith("##[localci] step summary:"):
                break
            m = _STEP.match(line)
            if m:
                key = m.group(1)
            out.append((key, line.rstrip("\n")))
    return out


def ci_log_steps(path):
    """`gh run view --log` output -> {job name: [(step key, line), ...]}.

    gh sometimes names every step of a job `UNKNOWN STEP`;
    those steps are told apart by the `##[group]Run ...` line each one starts with.
    """
    jobs = {}
    unknown = {}
    with open(path, encoding="utf-8", errors="replace") as f:
        for line in f:
            parts = line.rstrip("\n").split("\t", 2)
            if len(parts) < 3:
                continue
            job, step, rest = parts
            rest = re.sub(r"^﻿?\d{4}-\d\d-\d\dT[\d:.]+Z ?", "", rest)
            if step == "UNKNOWN STEP":
                if rest.startswith("##[group]Run "):
                    unknown[job] = unknown.get(job, 0) + 1
                step = f"UNKNOWN STEP {unknown.get(job, 0)}"
            jobs.setdefault(job, []).append((step, rest))
    return jobs


def failure_lines(path, limit=25):
    out = []
    with open(path, encoding="utf-8", errors="replace") as f:
        for line in f:
            if _FAIL_LINE.search(line):
                out.append(line.rstrip("\n"))
    seen, uniq = set(), []
    for ln in out:
        if ln not in seen:
            seen.add(ln)
            uniq.append(ln)
    return uniq[:limit]


# --------------------------------------------------------------------------
# Host side: source trees, image, containers.

def sh(cmd, **kw):
    kw.setdefault("check", True)
    return subprocess.run(cmd, text=True, **kw)


def out(cmd, **kw):
    return subprocess.run(cmd, text=True, check=True, capture_output=True, **kw).stdout.strip()


def git(repo, *args, **kw):
    return out(["git", "-C", repo, *args], **kw)


def mem_available_bytes():
    with open("/proc/meminfo", encoding="ascii") as f:
        for line in f:
            if line.startswith("MemAvailable:"):
                return int(line.split()[1]) * 1024
    return 0


def parse_size(text):
    m = re.fullmatch(r"(\d+(?:\.\d+)?)([kmgKMG]?)", text.strip())
    if not m:
        raise argparse.ArgumentTypeError(f"bad size {text!r}")
    mult = {"": 1, "k": 1024, "m": 1024 ** 2, "g": 1024 ** 3}[m.group(2).lower()]
    return int(float(m.group(1)) * mult)


def domain_ids():
    """ROS_DOMAIN_IDs for the gate's containers: never 52 or 99 (taken on this host).

    Every gate starts at the same id, so two gates on one host would share
    domains; acquire_lock() lets only one gate run at a time.
    """
    return [d for d in range(60, 233) if d not in (52, 99)]


def acquire_lock(path):
    """The host-wide gate lock (flock), held until the returned file is closed.

    Raises GateError naming the holder when another gate holds it.
    """
    os.makedirs(os.path.dirname(path), exist_ok=True)
    f = open(path, "a+", encoding="utf-8")
    try:
        fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        f.seek(0)
        holder = f.read().strip() or "unknown"
        f.close()
        raise GateError(f"another local CI gate is running on this host ({holder}; lock "
                        f"{path}). Its containers would share ROS domains with this run; "
                        "wait for it to finish.") from None
    f.seek(0)
    f.truncate()
    f.write(f"pid {os.getpid()}, started {time.strftime('%Y-%m-%d %H:%M:%S')}, "
            f"cwd {os.getcwd()}\n")
    f.flush()
    return f


ANYSHA = ["--upload-pack", "git -c uploadpack.allowAnySHA1InWant=true upload-pack"]


def fetch_commit(repo, sha, dest):
    """A depth-1 checkout of `sha` from `repo` at `dest`, as actions/checkout makes."""
    os.makedirs(dest)
    sh(["git", "init", "-q", dest])
    sh(["git", "-C", dest, "fetch", "-q", "--depth", "1", *ANYSHA, repo, sha])
    sh(["git", "-C", dest, "checkout", "-q", "--detach", sha])


def populate_submodules(repo, common_dir, sha, dest):
    """Check out every submodule (except update = none) at its gitlink, depth 1."""
    try:
        listing = out(["git", "-C", repo, "config", "--blob", f"{sha}:.gitmodules", "--list"])
    except subprocess.CalledProcessError:
        return
    mods = {}
    for line in listing.splitlines():
        key, _, val = line.partition("=")
        m = re.match(r"submodule\.(.+)\.(path|url|update)$", key)
        if m:
            mods.setdefault(m.group(1), {})[m.group(2)] = val
    for name, mod in mods.items():
        if mod.get("update") == "none" or "path" not in mod:
            continue
        entry = git(repo, "ls-tree", sha, mod["path"]).split()
        if len(entry) < 3 or entry[1] != "commit":
            continue
        link = entry[2]
        target = os.path.join(dest, mod["path"])
        shutil.rmtree(target, ignore_errors=True)
        store = os.path.join(common_dir, "modules", name)
        src = store if os.path.isdir(store) else mod["url"]
        try:
            fetch_commit(src, link, target)
        except subprocess.CalledProcessError:
            shutil.rmtree(target, ignore_errors=True)
            fetch_commit(mod["url"], link, target)


def image_ref(src_tree, ci_text):
    """Run the `image` job's key step on the host, in the commit's tree."""
    import yaml
    wf = yaml.safe_load(ci_text)
    steps = (wf.get("jobs", {}).get("image") or {}).get("steps") or []
    key = next((s for s in steps if s.get("id") == "key"), None)
    if key is None:
        raise GateError("ci.yml image job has no step with id: key")
    target = "dev"
    for s in steps:
        if str(s.get("uses", "")).startswith("docker/build-push-action"):
            target = (s.get("with") or {}).get("target", target)
    outfile = os.path.join(src_tree, ".localci-github-output")
    try:
        sh(["bash", "--noprofile", "--norc", "-eo", "pipefail", "-c", key["run"]],
           cwd=src_tree, env=dict(os.environ, GITHUB_OUTPUT=outfile), capture_output=True)
        with open(outfile, encoding="utf-8") as f:
            values = dict(ln.split("=", 1) for ln in f.read().splitlines() if "=" in ln)
    finally:
        if os.path.exists(outfile):
            os.remove(outfile)
    return values["ref"], target


def ensure_image(ref, target, src_tree, log_path):
    if subprocess.run(["docker", "image", "inspect", ref], capture_output=True).returncode == 0:
        return "present"
    with open(log_path, "a", encoding="utf-8") as log:
        if subprocess.run(["docker", "pull", ref], stdout=log, stderr=log).returncode == 0:
            return "pulled"
        log.write(f"\n== building {ref} (target {target}) ==\n")
        log.flush()
        rc = subprocess.run(["docker", "build", "--target", target, "-f", "docker/Dockerfile",
                             "-t", ref, "."], cwd=src_tree, stdout=log, stderr=log).returncode
    if rc != 0:
        raise GateError(f"image build failed (exit {rc}), see {log_path}")
    return "built"


def driver_script(job, uid, gid):
    """The bash script one container runs: every step, as the runner would."""
    lines = [
        "#!/bin/bash",
        f"# Generated by scripts/ci/local_ci.py for job {job.id}.",
        "mkdir -p /github/home /github/workflow",
        # actions/checkout marks the workspace safe for git. The gate's tree belongs
        # to the host user and the steps run as root, so git would refuse it as
        # "dubious ownership" (test_local_ci's main(['--list']) returned 2 in
        # docs). On CI root owns the checkout and submodules alike.
        "git config --global --add safe.directory '*'",
        ": > /github/step_summary.md",
        "failed=0",
        "finish() {",
        "  echo '##[localci] step summary:'; cat /github/step_summary.md 2>/dev/null",
        "  echo \"##[localci] memory.peak $(cat /sys/fs/cgroup/memory.peak 2>/dev/null"
        " || echo unknown)\"",
        f"  chown -R {uid}:{gid} {WORKSPACE} 2>/dev/null || true",
        "}",
        "trap finish EXIT",
    ]
    if job.setup_python:
        lines.append("export PIP_BREAK_SYSTEM_PACKAGES=1  # actions/setup-python: pip may install")
    for n, st in enumerate(job.steps, 1):
        shell = {"bash": "bash --noprofile --norc -eo pipefail",
                 "sh": "sh -e", "bash-default": "bash -e"}[st.shell]
        # ROS_DOMAIN_ID stays the gate's (docker run -e): CI isolates each job on its
        # own runner, the gate's containers share one host, so a step's "0" would
        # let two jobs see each other's nodes.
        exports = " ".join(f"{k}={shlex.quote(v)}" for k, v in st.env.items()
                           if k != "ROS_DOMAIN_ID")
        cond = []
        if st.run_if_ok:
            cond.append('[ "$failed" = 0 ]')
        if st.run_if_failed:
            cond.append('[ "$failed" = 1 ]')
        test = " || ".join(cond) if cond else "false"
        wd = st.workdir if st.workdir.startswith("/") else f"{WORKSPACE}/{st.workdir}"
        label = shlex.quote(f"{st.name}  [{st.origin}]")
        lines += [
            f"if {test}; then",
            f"  echo \"##[localci] step {n}: \"{label}",
            f"  ( cd {shlex.quote(wd)} && export {exports or 'LOCALCI=1'} "
            f"&& exec {shell} /localci/step{n:02d}.sh )",
            "  rc=$?",
            "  if [ $rc -ne 0 ]; then",
            f"    echo \"##[localci] step {n} FAILED (exit $rc): \"{label}",
            "    " + ("echo '##[localci] continue-on-error'" if st.continue_on_error
                      else "failed=1"),
            "  fi",
            "else",
            f"  echo \"##[localci] step {n} skipped: \"{label}",
            "fi",
        ]
    lines.append('exit "$failed"')
    return "\n".join(lines) + "\n"


@dataclass
class Running:
    job: GateJob
    name: str
    proc: subprocess.Popen
    log: object
    tree: str
    start: float
    domain: int
    deadline: float
    cgroup: str = None


def container_exists(name):
    """Does a container (running or not) with this exact name exist?"""
    return subprocess.run(["docker", "container", "inspect", name],
                          capture_output=True).returncode == 0


def container_memory(name):
    """memory.current of a running container (cgroup v2), or None."""
    try:
        cid = out(["docker", "inspect", "-f", "{{.Id}}", name])
    except subprocess.CalledProcessError:
        return None
    for base in (f"/sys/fs/cgroup/system.slice/docker-{cid}.scope",
                 f"/sys/fs/cgroup/docker/{cid}"):
        path = os.path.join(base, "memory.current")
        if os.path.exists(path):
            return path
    return None


def read_int(path):
    try:
        with open(path, encoding="ascii") as f:
            return int(f.read().split()[0])
    except (OSError, ValueError, IndexError):
        return 0


def cpu_args(a, slot):
    """docker run's CPU limit: the job's own cores, or a quota with --quota.

    CI's runner is a VM with --cpus CPUs of its own: no CFS quota, and an
    affinity mask of --cpus CPUs. Pinning matches both. A quota (cpu.max 200000
    100000) throttles the container and leaves every host core in its mask:
    timing tests that pass on CI fail on that throttling.
    """
    if a.quota:
        return ["--cpus", str(a.cpus)]
    return ["--cpuset-cpus", slot]


def admit(avail, still_growing, budget, min_free, idle=False):
    """May one more job start? Admission counts the job itself.

    avail: MemAvailable now; still_growing: what the running jobs are expected to
    add (Gate.reserve); budget: what the new job is expected to take at its peak.
    idle: no job of this gate runs. Then the job starts when its budget fits in
    what is available, without the --min-free floor: a floor that host memory
    never climbs back over would otherwise hold the gate for good.
    """
    if idle:
        return avail - budget >= 0
    return avail - still_growing - budget >= min_free


class Gate:
    def __init__(self, args):
        self.args = args
        self.created = []  # exact container names this run created
        # Unique per gate run: two runs on one commit (or a stale container of an
        # earlier run) never share a name, so cleanup removes only our own.
        self.token = secrets.token_hex(3)
        self.results = {}
        self.stop = False
        self.peaks_file = os.path.join(os.path.dirname(args.ccache_dir), "peaks.json")
        try:
            with open(self.peaks_file, encoding="utf-8") as f:
                self.peaks = json.load(f)
        except (OSError, ValueError):
            self.peaks = {}

    def budget(self, job):
        """A job's expected memory: its largest measured memory.peak, else the limit.

        A job without a measured peak can grow to its container's --memory limit
        and no further, so that limit is its budget until a passing run has
        measured it (peaks.json next to the ccache).
        """
        return min(self.peaks.get(job.id, self.args.memory), self.args.memory)

    def reserve(self, running):
        """Memory the running jobs are still expected to take: budget minus now."""
        total = 0
        for r in running:
            if r.cgroup is None:
                r.cgroup = container_memory(r.name)
            now = read_int(r.cgroup) if r.cgroup else 0
            total += max(0, self.budget(r.job) - now)
        return total

    def container_name(self, purpose):
        """localci-<sha8>-<run token>-<purpose>: a valid docker name, unique per run."""
        return f"localci-{self.sha8}-{self.token}-{purpose}"

    def claim(self, name):
        """Record `name` as this run's container, unless a container already has it.

        A name that exists belongs to someone else: it is never recorded, so
        remove_containers never force-removes a container this run did not create.
        """
        if container_exists(name):
            print(f"!! container {name} already exists and is not this gate run's: "
                  "not starting it, not removing it", flush=True)
            return False
        self.created.append(name)
        return True

    # -- cleanup ---------------------------------------------------------
    def remove_containers(self):
        for name in self.created:
            subprocess.run(["docker", "rm", "-f", name], capture_output=True)

    def on_signal(self, signum, _frame):
        print(f"\n!! signal {signum}: removing the gate's containers", flush=True)
        self.stop = True
        self.remove_containers()
        raise KeyboardInterrupt

    # -- running ---------------------------------------------------------
    def launch(self, job, domain, image, run_dir, src_trees):
        a = self.args
        name = self.container_name(job.id)
        if not self.claim(name):
            error = f"container name {name} already exists; the job did not run"
            # Overwrite a log an earlier run on this commit left, so the report
            # does not show its lines for this job.
            with open(os.path.join(run_dir, f"{job.id}.log"), "w", encoding="utf-8") as f:
                f.write(f"##[localci] {error}\n")
            self.results[job.id] = dict(result="CLASH", exit=None, minutes=0, counts={},
                                        peak_bytes=None, domain=domain, error=error)
            return None
        tree = os.path.join(run_dir, "work", job.id)
        shutil.rmtree(tree, ignore_errors=True)
        sh(["cp", "-a", src_trees["recursive" if job.submodules else "plain"], tree])
        ddir = os.path.join(run_dir, "drivers", job.id)
        shutil.rmtree(ddir, ignore_errors=True)
        os.makedirs(ddir)
        for n, st in enumerate(job.steps, 1):
            with open(os.path.join(ddir, f"step{n:02d}.sh"), "w", encoding="utf-8") as f:
                f.write(st.script if st.script.endswith("\n") else st.script + "\n")
        with open(os.path.join(ddir, "driver.sh"), "w", encoding="utf-8") as f:
            f.write(driver_script(job, os.getuid(), os.getgid()))
        cpus = a.cpus
        ncpu = str(a.workers)
        cmd = ["docker", "run", "--name", name, "--user", "0:0", "--entrypoint", "/bin/bash",
               "--memory", str(a.memory), "--memory-swap", str(a.memory),
               "-w", WORKSPACE,
               "-v", f"{tree}:{WORKSPACE}",
               "-v", f"{a.ccache_dir}/main:{WORKSPACE}/.ccache",
               "-v", f"{ddir}:/localci:ro",
               "-e", "HOME=/github/home", "-e", "CI=true",
               "-e", f"GITHUB_WORKSPACE={WORKSPACE}",
               "-e", "GITHUB_STEP_SUMMARY=/github/step_summary.md",
               "-e", "GITHUB_OUTPUT=/github/output", "-e", "RUNNER_OS=Linux",
               "-e", f"ROS_DOMAIN_ID={domain}",
               # The CPU count CI's tools see (xdist -n logical, colcon, make): the
               # container itself sees every host core.
               "-e", f"PYTEST_XDIST_AUTO_NUM_WORKERS={ncpu}",
               "-e", f"MAKEFLAGS=-j{ncpu}",
               "-e", "COLCON_DEFAULTS_FILE=/localci/colcon-defaults.yaml"]
        with open(os.path.join(ddir, "colcon-defaults.yaml"), "w", encoding="utf-8") as f:
            f.write(f"build:\n  parallel-workers: {ncpu}\ntest:\n  parallel-workers: {ncpu}\n")
        if not a.quota:
            job._slot = self.free_slots.pop(0)
        cmd += cpu_args(a, getattr(job, "_slot", None))
        cmd += job.docker_options
        cmd += [image, "/localci/driver.sh"]
        log = open(os.path.join(run_dir, f"{job.id}.log"), "w", encoding="utf-8")
        log.write(f"##[localci] job {job.id} ({job.workflow_job} {json.dumps(job.matrix)[:200]})\n"
                  f"##[localci] commit {self.sha} image {image}\n"
                  f"##[localci] container {name} cpus {cpus} workers {ncpu} "
                  f"memory {a.memory / 1024 ** 3:.1f} GiB "
                  f"{' '.join(cpu_args(a, getattr(job, '_slot', None)))} ROS_DOMAIN_ID {domain}\n"
                  f"##[localci] started {time.strftime('%Y-%m-%d %H:%M:%S')}\n")
        log.flush()
        proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT,
                                stdin=subprocess.DEVNULL, start_new_session=True)
        now = time.time()
        return Running(job, name, proc, log, tree, now, domain,
                       now + job.timeout_minutes * 60)

    def finish(self, r, timed_out=False, stopped=False):
        rc = r.proc.wait()
        oom = False
        try:
            oom = out(["docker", "inspect", "-f", "{{.State.OOMKilled}}", r.name]) == "true"
        except subprocess.CalledProcessError:
            pass
        subprocess.run(["docker", "rm", "-f", r.name], capture_output=True)
        minutes = (time.time() - r.start) / 60
        r.log.write(f"##[localci] finished {time.strftime('%Y-%m-%d %H:%M:%S')} exit {rc}"
                    f"{' OOM-killed' if oom else ''}{' TIMEOUT' if timed_out else ''}"
                    f"{' STOPPED (--fail-fast)' if stopped else ''}\n")
        r.log.close()
        if getattr(r.job, "_slot", None):
            self.free_slots.append(r.job._slot)
        result = "pass" if rc == 0 and not timed_out else (
            "TIMEOUT" if timed_out else ("OOM" if oom else "FAIL"))
        if stopped:
            result = "STOPPED"
        log_path = os.path.join(self.run_dir, f"{r.job.id}.log")
        counts = count_tests(local_log_steps(log_path))
        peak = None
        with open(log_path, encoding="utf-8", errors="replace") as f:
            for line in f:
                m = re.match(r"##\[localci\] memory\.peak (\d+)", line)
                if m:
                    peak = int(m.group(1))
        self.results[r.job.id] = dict(result=result, exit=rc, minutes=round(minutes, 1),
                                      counts=counts, peak_bytes=peak, domain=r.domain)
        if peak and result == "pass":
            # The largest peak seen, so one light run does not shrink a budget.
            self.peaks[r.job.id] = max(peak, self.peaks.get(r.job.id, 0))
            with open(self.peaks_file, "w", encoding="utf-8") as f:
                json.dump(self.peaks, f, indent=1, sort_keys=True)
        if not self.args.keep_trees:
            try:
                shutil.rmtree(r.tree)
            except OSError:
                self.leftover.append(r.tree)
        print(f"   {r.job.id}: {result} in {minutes:.1f} min "
              f"({fmt_counts(counts)})", flush=True)

    def run(self, jobs, image, run_dir, src_trees):
        a = self.args
        self.run_dir = run_dir
        self.leftover = []
        nproc = os.cpu_count() or 4
        if not a.quota:
            width = max(1, int(a.cpus))
            self.free_slots = [f"{i}-{i + width - 1}" for i in range(0, nproc - width + 1, width)]
            slots = len(self.free_slots)
        else:
            slots = max(1, int(nproc // a.cpus))
        parallel = min(a.parallel or slots, slots)
        ids = iter(domain_ids())
        pending = list(jobs)
        running = []
        last_launch = 0.0
        held, held_at = None, 0.0
        print(f"== {len(jobs)} jobs, at most {parallel} at once "
              f"(cpus {a.cpus}{' quota' if a.quota else ' pinned'}, "
              f"memory {a.memory / 1024 ** 3:.1f} GiB, "
              f"hold under {a.min_free / 1024 ** 3:.0f} GiB available)", flush=True)
        while pending or running:
            for r in list(running):
                if r.proc.poll() is not None:
                    running.remove(r)
                    self.finish(r)
                elif time.time() > r.deadline:
                    subprocess.run(["docker", "rm", "-f", r.name], capture_output=True)
                    running.remove(r)
                    self.finish(r, timed_out=True)
            red = [k for k, v in self.results.items() if v["result"] != "pass"]
            if red and getattr(a, "fail_fast", False):
                print(f"!! --fail-fast: {red[0]} {self.results[red[0]]['result']}; stopping "
                      f"{len(running)} running job(s), {len(pending)} not started", flush=True)
                for r in running:
                    subprocess.run(["docker", "rm", "-f", r.name], capture_output=True)
                    self.finish(r, stopped=True)
                return
            can = pending and len(running) < parallel and time.time() - last_launch >= a.stagger
            if can:
                avail = mem_available_bytes()
                # Available now, minus what the running jobs will still grow by and
                # what the next job will take (Gate.budget), must stay >= --min-free.
                growing = self.reserve(running)
                # The first pending job that fits, so one large job does not hold
                # back smaller ones behind it. With nothing running, a job needs
                # only its budget (admit's idle case).
                fits = next((j for j in pending
                             if admit(avail, growing, self.budget(j), a.min_free,
                                      idle=not running)), None)
                need = self.budget(fits or pending[0])
                free = avail - growing - need
                quiet = os.path.exists(a.quiet_file)
                if fits is None or quiet:
                    key = "quiet" if quiet else "memory"
                    if held != key or time.time() - held_at > 300:
                        why = (f"QUIET file {a.quiet_file}" if quiet else
                               f"{avail / 1024 ** 3:.1f} GiB available < "
                               f"{pending[0].id}'s {need / 1024 ** 3:.1f} GiB budget"
                               if not running else
                               f"{avail / 1024 ** 3:.1f} GiB available, "
                               f"{free / 1024 ** 3:.1f} GiB after the running jobs' "
                               f"expected growth and {pending[0].id}'s "
                               f"{need / 1024 ** 3:.1f} GiB budget "
                               f"< {a.min_free / 1024 ** 3:.0f} GiB")
                        print(f"   holding new containers ({len(running)} running): {why}",
                              flush=True)
                        held, held_at = key, time.time()
                else:
                    held = None
                    job = fits
                    pending.remove(job)
                    r = self.launch(job, next(ids), image, run_dir, src_trees)
                    if r is None:  # name clash: the job failed, reported as CLASH
                        continue
                    running.append(r)
                    last_launch = time.time()
                    print(f"-> {job.id} started ({r.name}, ROS_DOMAIN_ID {r.domain}, "
                          f"{avail / 1024 ** 3:.1f} GiB available, budget "
                          f"{need / 1024 ** 3:.1f} GiB)", flush=True)
                    continue
            time.sleep(2)


def fmt_counts(c):
    if not c or not any(c.values()):
        return "no test summary"
    parts = [f"{c['passed']} passed"]
    for k in ("failed", "errors", "skipped"):
        if c.get(k):
            parts.append(f"{c[k]} {k}")
    return ", ".join(parts)


# Longest first (minutes of a CI run), so the long jobs do not start last.
ORDER = ["colcon-lf-1", "lint", "colcon-lf-2", "runtime-smoke-corr-relay-burst",
         "runtime-smoke-corr-loop-two-group"]


# Short jobs that fail on a text change start first, so --fail-fast stops a red
# run within minutes; then the longest first.
CHEAP = ["docs"]


def order_jobs(jobs):
    rank = {j: i for i, j in enumerate(CHEAP + ORDER)}
    return sorted(jobs, key=lambda j: (rank.get(j.id, len(rank)), jobs.index(j)))


def changed_paths(root, base, sha):
    """The files `sha` changes against its merge base with `base`, as CI's PR diff."""
    try:
        mb = git(root, "merge-base", base, sha)
    except subprocess.CalledProcessError:
        raise GateError(f"no merge base of {sha[:8]} and {base} (git fetch it, or pass "
                        "--all)") from None
    return git(root, "diff", "--no-renames", "--name-only", mb, sha)


def classify(root, paths):
    """scripts/ci/classify.sh of the working tree on the changed paths: its outputs."""
    script = os.path.join(root, "scripts", "ci", "classify.sh")
    if not os.path.exists(script):
        raise GateError(f"{script} is missing (an older checkout?); pass --all or --jobs")
    r = subprocess.run([script], input=paths + "\n", text=True, capture_output=True)
    if r.returncode != 0:
        raise GateError(f"scripts/ci/classify.sh failed:\n{r.stderr}")
    return dict(ln.split("=", 1) for ln in r.stdout.splitlines() if "=" in ln)


def select_changed(jobs, outputs):
    """The jobs whose `if:` holds for these `changes` outputs; a job without one runs.

    An entry none of whose steps runs (a runtime-smoke group the diff does not
    need) is dropped: in CI it only checks out. Plan the jobs with the same
    outputs (`plan(read, sha, outputs)`) so the step conditions see them."""
    ctx = {"needs": {"changes": {"outputs": outputs}}}
    return [j for j in jobs if (not j.job_if or evaluate(j.job_if, ctx))
            and any(s.run_if_ok for s in j.steps)]


def select(jobs, spec):
    if not spec:
        return jobs
    want = [s.strip() for s in spec.split(",") if s.strip()]
    chosen, unknown = [], []
    for w in want:
        hit = [j for j in jobs if j.id == w or j.workflow_job == w]
        if not hit:
            unknown.append(w)
        chosen += [j for j in hit if j not in chosen]
    if unknown:
        raise GateError(f"unknown job(s) {', '.join(unknown)}; see --list")
    return chosen


def main(argv=None):
    ap = argparse.ArgumentParser(prog="scripts/local_ci.sh", description=__doc__.split("\n")[0])
    ap.add_argument("--commit", default="HEAD",
                    help="test this commit instead of HEAD, e.g. a PR head whose CI run "
                    "failed (its own ci.yml decides the jobs)")
    ap.add_argument("--base", help="test the merge of HEAD into this ref, as CI tests a PR "
                    "(default: HEAD as committed)")
    ap.add_argument("--jobs", help="comma-separated jobs (see --list); a workflow job name "
                    "selects all its matrix entries")
    ap.add_argument("--list", action="store_true", help="list the selected jobs and exit")
    ap.add_argument("--all", action="store_true", help="run every job, not only the jobs CI "
                    "would run for the diff against --base (default origin/main)")
    ap.add_argument("--fail-fast", action="store_true", help="stop every job at the first "
                    "job that does not pass")
    # CI's runner for this private repo has 2 logical CPUs: xdist's `-n logical`
    # prints "created: 2/2 workers" in every colcon-lf shard.
    # Public repositories get 4 (rcllf: --cpus 4).
    ap.add_argument("--cpus", type=float, default=float(os.environ.get("LOCAL_CI_CPUS", 2)),
                    help="CPUs per container, as on the CI runner (default 2)")
    ap.add_argument("--workers", type=int, default=int(os.environ.get("LOCAL_CI_WORKERS", 2)),
                    help="CPU count the tools see (xdist, colcon, make); CI's runner reports 2 "
                    "(\"created: 2/2 workers\" in colcon-lf)")
    ap.add_argument("--quota", action="store_true",
                    help="limit each container by a CPU quota of --cpus instead of pinning "
                    "it to its own --cpus cores (a quota throttles the container, which a "
                    "CI VM never shows)")
    # GitHub's 2-CPU runner for private repos has 7 GB of RAM (GitHub's runner
    # docs; CI's logs do not print it), so a job that passes CI fits 8 GiB. The
    # limit is also the memory budget of a job without a measured peak
    # (Gate.budget). Measured memory.peak per job, from a full gate run's
    # summary.json (memory.peak counts page cache too, so these are upper bounds):
    #   lint 7.45 GiB
    #   runtime-smoke-*  3.68 (brake-fusion) .. 4.88 (same-tag) GiB
    #   colcon-lf-1..4  3.80 .. 4.62 GiB;  binding-release 2.22 GiB;  docs 0.07 GiB
    # The largest, lint's 7.45 GiB, is why an unmeasured job is budgeted at the
    # whole 8 GiB limit and not at a typical job's ~4 GiB.
    ap.add_argument("--memory", type=parse_size,
                    default=parse_size(os.environ.get("LOCAL_CI_MEMORY", "8g")),
                    help="memory limit per container, and the budget of a job without a "
                    "measured peak (default 8g)")
    ap.add_argument("--parallel", type=int, default=0, help="at most this many containers "
                    "(default: cores / --cpus)")
    # On a shared machine no container starts while less than 6 GB is available;
    # admission keeps that true after the new job's budget. A first run (every job
    # unmeasured, 8 GiB budgets) ran two containers at a time with 19-22 GiB
    # available on a 31 GB machine.
    ap.add_argument("--min-free", type=parse_size, default=parse_size("6g"),
                    help="hold new containers while less memory is available (default 6g); "
                         "with nothing running, a job starts when its budget fits")
    ap.add_argument("--stagger", type=float, default=20.0,
                    help="seconds between two container starts (default 20)")
    ap.add_argument("--image", help="use this image instead of CI's ci-dev-<key> image")
    ap.add_argument("--keep-trees", action="store_true", help="keep each job's tree")
    ap.add_argument("--quiet-file", help="refuse to start while this file exists")
    a = ap.parse_args(argv)
    t0 = time.time()

    try:
        root = out(["git", "rev-parse", "--show-toplevel"])
    except subprocess.CalledProcessError:
        print("run scripts/local_ci.sh inside the repository", file=sys.stderr)
        return 2
    common = os.path.abspath(os.path.join(
        root, out(["git", "-C", root, "rev-parse", "--git-common-dir"])))
    main_root = os.path.dirname(common)
    a.quiet_file = a.quiet_file or os.environ.get(
        "RCLLF_QUIET_FILE", os.path.join(main_root, "output", "experiments", "QUIET"))
    a.ccache_dir = os.environ.get("LOCAL_CI_CCACHE",
                                  os.path.expanduser("~/.cache/rcllf-local-ci/ccache"))

    try:
        head = git(root, "rev-parse", "--verify", "-q", f"{a.commit}^{{commit}}")
    except subprocess.CalledProcessError:
        raise GateError(f"--commit {a.commit}: no such commit in {root} "
                        "(git fetch it first)") from None
    sha = head
    if a.base:
        sha = merge_commit(root, a.base, head)

    def read(path):
        return out(["git", "-C", root, "show", f"{sha}:{path}"])

    if a.jobs or a.all:
        jobs = plan(read, sha)
        if a.jobs:
            jobs = select(jobs, a.jobs)
    else:
        base = a.base or "origin/main"
        paths = changed_paths(root, base, head)
        outputs = classify(root, paths)
        total = len(plan(read, sha))
        jobs = select_changed(plan(read, sha, outputs), outputs)
        n = len([p for p in paths.splitlines() if p])
        print(f"== {n} files changed against {base}: "
              f"{' '.join(f'{k}={v}' for k, v in outputs.items())}; "
              f"{len(jobs)} of {total} jobs (--all runs every job)", flush=True)
    jobs = order_jobs(jobs)
    if a.list:
        for j in jobs:
            print(f"{j.id:40s} {len(j.steps):2d} steps  submodules={j.submodules or '-'}"
                  f"  timeout={j.timeout_minutes} min")
        return 0

    if os.path.exists(a.quiet_file):
        print(f"QUIET file {a.quiet_file} exists; the machine is reserved. Not starting.",
              file=sys.stderr)
        with open(a.quiet_file, encoding="utf-8", errors="replace") as f:
            sys.stderr.write(f.read())
        return 3
    # One gate per host: the ROS domain ids and the memory admission assume it.
    lock = acquire_lock(os.environ.get("LOCAL_CI_LOCK", os.path.join(
        main_root, "output", "experiments", "local-ci", "gate.lock")))
    try:
        return _run_gate(a, root, common, sha, read, jobs, t0)
    finally:
        lock.close()


def _run_gate(a, root, common, sha, read, jobs, t0):
    if a.commit == "HEAD" and git(root, "status", "--porcelain", "--untracked-files=no"):
        print("note: uncommitted changes are not tested; the gate tests the commit "
              f"{sha[:8]}", flush=True)

    sha8 = sha[:8]
    run_dir = os.path.join(root, "output", "experiments", "local-ci", sha8)
    if os.path.isdir(run_dir):
        for name in os.listdir(run_dir):
            if name.endswith(".log") or name in ("summary.json", "summary.md"):
                os.remove(os.path.join(run_dir, name))
    os.makedirs(os.path.join(run_dir, "work"), exist_ok=True)
    os.makedirs(os.path.join(a.ccache_dir, "main"), exist_ok=True)

    gate = Gate(a)
    gate.sha, gate.sha8 = sha, sha8
    signal.signal(signal.SIGINT, gate.on_signal)
    signal.signal(signal.SIGTERM, gate.on_signal)
    merged = f" (merge of HEAD into {a.base})" if a.base else ""
    print(f"== local CI gate: commit {sha8}{merged}"
          f", logs in {run_dir}", flush=True)
    src_trees = {}
    image = a.image
    try:
        for kind in ("plain", "recursive"):
            dest = os.path.join(run_dir, "work", f"src-{kind}")
            shutil.rmtree(dest, ignore_errors=True)
            fetch_commit(root, sha, dest)
            if kind == "recursive":
                populate_submodules(root, common, sha, dest)
            src_trees[kind] = dest
        if not image:
            ref, target = image_ref(src_trees["plain"], read(CI_WORKFLOW))
            how = ensure_image(ref, target, src_trees["recursive"],
                               os.path.join(run_dir, "image.log"))
            image = ref
            print(f"== image {image} ({how})", flush=True)
        gate.run(jobs, image, run_dir, src_trees)
    except KeyboardInterrupt:
        gate.remove_containers()
        print("interrupted; containers removed", file=sys.stderr)
        return 130
    finally:
        gate.remove_containers()
        for kind, dest in src_trees.items():
            shutil.rmtree(dest, ignore_errors=True)
        if getattr(gate, "leftover", None):
            cleanup_root_owned(gate, image, run_dir)

    wall = (time.time() - t0) / 60
    return report(gate, jobs, run_dir, sha, wall)


def cleanup_root_owned(gate, image, run_dir):
    """Job trees the container could not hand back: remove them as root, by exact name."""
    name = gate.container_name("cleanup")
    if not gate.claim(name):
        return
    rels = [os.path.relpath(t, run_dir) for t in gate.leftover]
    subprocess.run(["docker", "run", "--rm", "--name", name, "--user", "0:0", "--entrypoint",
                    "rm", "-v", f"{run_dir}:/run", image, "-rf",
                    *[f"/run/{r}" for r in rels]], capture_output=True)


def merge_commit(root, base, head):
    """The commit CI tests for a PR: HEAD merged into `base` (a temporary worktree)."""
    base_sha = git(root, "rev-parse", base)
    tmp = os.path.join(root, "output", "experiments", "local-ci", f"merge-{head[:8]}")
    shutil.rmtree(tmp, ignore_errors=True)
    sh(["git", "-C", root, "worktree", "add", "-q", "--detach", tmp, base_sha])
    try:
        r = subprocess.run(["git", "-C", tmp, "-c", "user.name=local-ci", "-c",
                            "user.email=local-ci@localhost", "merge", "-q", "--no-edit",
                            "--no-ff", head], text=True, capture_output=True)
        if r.returncode != 0:
            raise GateError(f"HEAD does not merge cleanly into {base}:\n{r.stdout}{r.stderr}")
        return git(tmp, "rev-parse", "HEAD")
    finally:
        subprocess.run(["git", "-C", root, "worktree", "remove", "--force", tmp],
                       capture_output=True)


def report(gate, jobs, run_dir, sha, wall):
    rows = []
    for j in jobs:
        r = gate.results.get(j.id, dict(result="NOT RUN", minutes=0, counts={}, peak_bytes=None))
        rows.append((j.id, r["result"], fmt_counts(r["counts"]), r["minutes"],
                     f"{r['peak_bytes'] / 1024 ** 3:.1f}" if r.get("peak_bytes") else "-"))
    w = max(len(r[0]) for r in rows) if rows else 10
    lines = [f"{'job':{w}s}  {'result':7s}  {'min':>5s}  {'peak GiB':>8s}  tests"]
    for jid, res, cnt, mins, peak in rows:
        lines.append(f"{jid:{w}s}  {res:7s}  {mins:5.1f}  {peak:>8s}  {cnt}")
    failed = [r for r in rows if r[1] != "pass"]
    lines.append(f"build-and-test (aggregate): {'FAIL' if failed else 'pass'}, "
                 f"{len(rows) - len(failed)}/{len(rows)} jobs passed")
    lines.append(f"wall time {wall:.1f} min, commit {sha[:8]}")
    table = "\n".join(lines)
    print("\n" + table)
    for jid, res, *_ in failed:
        if res in ("STOPPED", "NOT RUN"):
            continue
        log = os.path.join(run_dir, f"{jid}.log")
        print(f"\n--- {jid}: {res} ({log})")
        if gate.results.get(jid, {}).get("error"):
            print(f"  {gate.results[jid]['error']}")
        if os.path.exists(log):
            for ln in failure_lines(log):
                print(f"  {ln}")
    with open(os.path.join(run_dir, "summary.md"), "w", encoding="utf-8") as f:
        f.write(table + "\n")
    with open(os.path.join(run_dir, "summary.json"), "w", encoding="utf-8") as f:
        json.dump(dict(commit=sha, wall_minutes=round(wall, 1), results=gate.results,
                       args={k: v for k, v in vars(gate.args).items()
                             if isinstance(v, (str, int, float, bool, type(None)))}),
                  f, indent=2)
    return 1 if failed else 0


def counts_main(argv):
    """`local_ci.py counts LOG [--ci]`: the gate's test counts of a log, per job."""
    ap = argparse.ArgumentParser(prog="local_ci.py counts")
    ap.add_argument("log")
    ap.add_argument("--ci", action="store_true", help="a `gh run view --log` file")
    a = ap.parse_args(argv)
    if a.ci:
        for job, lines in sorted(ci_log_steps(a.log).items()):
            print(f"{job:45s} {fmt_counts(count_tests(lines))}")
    else:
        print(fmt_counts(count_tests(local_log_steps(a.log))))
    return 0


if __name__ == "__main__":
    if len(sys.argv) > 1 and sys.argv[1] == "counts":
        sys.exit(counts_main(sys.argv[2:]))
    try:
        sys.exit(main())
    except GateError as e:
        print(f"local CI gate: {e}", file=sys.stderr)
        sys.exit(2)
