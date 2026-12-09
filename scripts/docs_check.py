#!/usr/bin/env python3
# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
"""Docs command check: run the marked command blocks of the docs pages and compare
their output with the output blocks the pages show.

A page in the mkdocs.yml nav takes part when it carries `<!-- doccheck page -->`.
Each marker is one HTML comment line, then one blank line, then the fence, at the
fence's indentation:

  <!-- doccheck page [cwd=/workspace/packages] -->   the page is checked; its shell
                                                    starts in cwd (default /workspace)
  <!-- doccheck run [rc=N] [stop=S] [via=dev] -->   before a bash fence: run it in the
        page shell. rc: the exit code of its last line (default 0; earlier lines must
        exit 0). stop: after S seconds send SIGINT to the last line (the reader's
        Ctrl-C). via=dev: the block is one `docker compose run --rm dev <cmd>` line,
        and <cmd> runs in /workspace of this container
  <!-- doccheck skip reason=R -->                   before a bash fence: not run;
        R is one of host, gui, hardware, edit, placeholder
  <!-- doccheck expect [exact] [anyorder=A-B] [mask=NAME] -->   before an output
        fence: compare with the output of the previous run block. Several expect
        fences after one run block are one output. Default: the shown lines appear
        in the actual output in their order (an excerpt); lines of different launch
        processes (`[name-N] ` prefix) are compared per process. exact: the whole
        output. anyorder=A-B: lines A to B of this fence in any order. mask: a named
        mask (MASKS) for a variation the page itself states
  <!-- doccheck write path=P -->                    before any fence: the reader writes
        the fence's content to P (absolute, or relative to the shell's directory) here

On a marked page every bash fence needs a run or a skip marker. In a shown line,
`[...]` matches one bracket group, `...` matches any text, and a line that is only
`...` is a gap. Both sides are normalised with RULES first.

Usage:
  scripts/docs_check.py --lint                 parse the markers of every page, run nothing
  scripts/docs_check.py [--pages a.md,b.md]    run the pages in this shell (the dev image,
                                               checkout at /workspace, workspace built)
  scripts/docs_check.py --image IMG [...]      the same in one container of IMG
  scripts/docs_check.py --rematch [--pages ..] compare the recorded logs again, run nothing

Every page runs in its own bash session with ROS_DOMAIN_ID = domain base + k and
RTI_PORT = rti port base + 10k (the next free port if that one is taken), and starts
with empty packages/lf-analysis/ and packages/lf-generated/: what they hold is moved
into the page's log directory before the page and back after it. Output: one PASS,
FAIL or SKIP line per block and a SUMMARY line; exit 1 on any failure, 2 on a usage
or marker error. Logs: --logs (default output/docs-check/).
"""

import argparse
import difflib
import hashlib
import itertools
import os
import queue
import re
import shlex
import shutil
import signal
import socket
import subprocess
import sys
import threading
import time
from dataclasses import dataclass, field

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WORKSPACE = "/workspace"

# Normaliser rules: they mask a field that varies per run and never drop a line.
# A new rule needs a measured example of the field it masks.
RULES = [
    ("ros-stamp", re.compile(r"\[\d{10}\.\d{9}\]"), "[<stamp>]"),
    ("lf-start", re.compile(r"Start execution on .*? ---- plus \d+ nanoseconds"),
     "Start execution on <date> ---- plus <ns> nanoseconds"),
    ("lf-physical", re.compile(r"Elapsed physical time \(in nsec\): [\d,]+"),
     "Elapsed physical time (in nsec): <n>"),
    ("steady-ns", re.compile(r'"steady_ns":\d+'), '"steady_ns":<n>'),
    ("pid", re.compile(r"pid \[?\d+"), "pid <pid>"),
    ("duration", re.compile(r"\[(\d+min )?\d+(\.\d+)?s\]"), "[<t>]"),
    ("run-epoch", re.compile(r"run_epoch \d+"), "run_epoch <n>"),
]

# Named masks for a variation that the page itself states, applied to both sides of
# the fences that name them.
MASKS = {
    # Plain ROS 2 fan-in (How rcllf Works, two publishers): which publisher arrives first varies, and
    # so does the first seq, by when the processes start and discover each other (a
    # run on a loaded host delivered seq 10 first; the page shows seq 0).
    "fanin-order": [(re.compile(r'"i":\d+,"pub":"[ab]","seq":\d+'),
                     '"i":<i>,"pub":<pub>,"seq":<seq>')],
    # What the LF runtime prints on Ctrl-C depends on when the SIGINT arrives
    # (Your First LF Run, step 6).
    "ctrl-c-time": [(re.compile(r"timestamp \(\d+, \d+\)"), "timestamp (<t>, <m>)"),
                    (re.compile(r"Elapsed logical time \(in nsec\): [\d,]+"),
                     "Elapsed logical time (in nsec): <n>")],
}

SKIP_REASONS = ("host", "gui", "hardware", "edit", "placeholder")
SHELL_LANGS = ("bash", "sh", "shell")
MARKER = re.compile(r"^(\s*)<!--\s*doccheck\b(.*?)-->\s*$")
FENCE_OPEN = re.compile(r"^(\s*)(`{3,}|~{3,})\s*([^\s`{]*)")
ANSI = re.compile(r"\x1b\[[0-9;?]*[A-Za-z]")
PROCESS = re.compile(r"^\[([A-Za-z0-9_.:/\-]+-\d+)\] ")
VIA_DEV = re.compile(r"^docker compose run --rm dev (.+)$")

BLOCK_TIMEOUT = 300
PAGE_TIMEOUT = 20 * 60
STOP_GRACE = 20
# Exit codes of a block stopped with SIGINT: 0, 130 (killed by SIGINT), 124 (timeout)
# and 2: ros2cli returns signal.SIGINT when a verb such as `ros2 lf launch` is
# interrupted (ros2cli/cli.py: `except KeyboardInterrupt: rc = signal.SIGINT`).
STOPPED_RC = (0, 2, 124, 130)


class MarkerError(Exception):
    pass


# ---------------------------------------------------------------------------
# Parsing


@dataclass
class Fence:
    line: int  # 1-based line of the opening fence
    indent: int
    lang: str
    body: list


@dataclass
class Expect:
    line: int
    body: list
    exact: bool = False
    anyorder: tuple = None
    mask: str = None


@dataclass
class Step:
    kind: str  # run, skip, write
    line: int
    body: list = field(default_factory=list)
    rc: int = 0
    stop: float = None
    via: str = None
    reason: str = None
    path: str = None
    expects: list = field(default_factory=list)


@dataclass
class Page:
    path: str  # relative to docs/
    cwd: str = WORKSPACE
    steps: list = field(default_factory=list)


def _attrs(text, where):
    words = shlex.split(text)
    if not words:
        raise MarkerError(f"{where}: empty doccheck marker")
    kind, out = words[0], {}
    for w in words[1:]:
        k, sep, v = w.partition("=")
        out[k] = v if sep else True
    return kind, out


ALLOWED = {
    "page": {"cwd"},
    "run": {"rc", "stop", "via"},
    "skip": {"reason"},
    "expect": {"exact", "anyorder", "mask"},
    "write": {"path"},
}


def _fences(lines):
    """Every fenced block: (Fence, index of its closing line)."""
    out, i = [], 0
    while i < len(lines):
        m = FENCE_OPEN.match(lines[i])
        if not m:
            i += 1
            continue
        indent, ticks, lang = len(m.group(1)), m.group(2), m.group(3).lower()
        close = re.compile(rf"^\s*{re.escape(ticks[0])}{{{len(ticks)},}}\s*$")
        j = i + 1
        while j < len(lines) and not close.match(lines[j]):
            j += 1
        body = [ln[indent:] if ln[:indent].strip() == "" else ln.lstrip()
                for ln in lines[i + 1:j]]
        out.append(Fence(i + 1, indent, lang, body))
        i = j + 1
    return out


def _fenced_lines(lines, fences=None):
    """Line numbers (1-based) of the fences and their content."""
    inside = set()
    for f in fences if fences is not None else _fences(lines):
        inside.update(range(f.line, f.line + len(f.body) + 2))
    return inside


def parse_page(rel, text):
    """The doccheck steps of one page, or None when the page is not marked."""
    lines = text.splitlines()
    fences = _fences(lines)
    by_line = {f.line: f for f in fences}
    inside = _fenced_lines(lines, fences)
    markers = {}
    page = None
    for n, ln in enumerate(lines, 1):
        m = MARKER.match(ln)
        if not m or n in inside:
            continue
        where = f"{rel}:{n}"
        kind, attrs = _attrs(m.group(2), where)
        if kind not in ALLOWED:
            raise MarkerError(f"{where}: unknown doccheck marker '{kind}'")
        bad = set(attrs) - ALLOWED[kind]
        if bad:
            raise MarkerError(f"{where}: doccheck {kind} takes no {', '.join(sorted(bad))}")
        if kind == "page":
            if page is not None:
                raise MarkerError(f"{where}: second doccheck page marker")
            page = Page(rel, attrs.get("cwd", WORKSPACE))
            continue
        # The marker, one blank line, then the fence at the marker's indentation.
        if n + 1 > len(lines) or lines[n].strip() != "":
            raise MarkerError(f"{where}: a blank line must follow the marker (without it "
                              "MkDocs wraps a fence in a list item into a <p>)")
        f = by_line.get(n + 2)
        if f is None:
            raise MarkerError(f"{where}: the marker must be followed by a blank line and a fence")
        if f.indent != len(m.group(1)):
            raise MarkerError(f"{where}: the marker is not at the fence's indentation")
        markers[f.line] = (kind, attrs, where)
    if page is None:
        if markers:
            first = next(iter(markers.values()))[2]
            raise MarkerError(f"{first}: doccheck marker on a page without <!-- doccheck page -->")
        return None
    last_run = None
    for f in fences:
        kind, attrs, where = markers.get(f.line, (None, {}, f"{rel}:{f.line}"))
        if kind is None:
            if f.lang in SHELL_LANGS:
                raise MarkerError(f"{where}: {f.lang} fence without a doccheck run or skip marker")
            continue
        if kind in ("run", "skip") and f.lang not in SHELL_LANGS:
            raise MarkerError(f"{where}: doccheck {kind} needs a bash fence, not '{f.lang}'")
        if kind == "run":
            st = Step("run", f.line, body=f.body)
            try:
                st.rc = int(attrs.get("rc", 0))
                st.stop = float(attrs["stop"]) if "stop" in attrs else None
            except ValueError as e:
                raise MarkerError(f"{where}: {e}") from None
            st.via = attrs.get("via")
            if st.via is not None:
                cmds = [ln for ln in f.body if ln.strip()]
                if st.via != "dev" or len(cmds) != 1 or not VIA_DEV.match(cmds[0].strip()):
                    raise MarkerError(f"{where}: via=dev needs one `docker compose run --rm dev "
                                      "<cmd>` line")
            page.steps.append(st)
            last_run = st
        elif kind == "skip":
            reason = attrs.get("reason")
            if reason not in SKIP_REASONS:
                raise MarkerError(f"{where}: skip needs reason= one of {', '.join(SKIP_REASONS)}")
            page.steps.append(Step("skip", f.line, body=f.body, reason=reason))
            last_run = None
        elif kind == "write":
            path = attrs.get("path")
            if not path or path is True:
                raise MarkerError(f"{where}: write needs path=")
            page.steps.append(Step("write", f.line, body=f.body, path=path))
        elif kind == "expect":
            if last_run is None:
                raise MarkerError(f"{where}: expect without a run block before it")
            ex = Expect(f.line, f.body, exact=bool(attrs.get("exact")), mask=attrs.get("mask"))
            if ex.mask is not None and ex.mask not in MASKS:
                raise MarkerError(f"{where}: unknown mask '{ex.mask}' (known: {', '.join(MASKS)})")
            if "anyorder" in attrs:
                m2 = re.fullmatch(r"(\d+)-(\d+)", str(attrs["anyorder"]))
                if not m2 or not 1 <= int(m2.group(1)) < int(m2.group(2)) <= len(f.body):
                    raise MarkerError(f"{where}: anyorder=A-B needs 1 <= A < B <= {len(f.body)}")
                ex.anyorder = (int(m2.group(1)), int(m2.group(2)))
                if ex.anyorder[1] - ex.anyorder[0] > 5:
                    raise MarkerError(f"{where}: anyorder spans at most 6 lines")
            if last_run.expects and last_run.expects[0].exact != ex.exact:
                raise MarkerError(f"{where}: the expect fences of one run block differ in 'exact'")
            last_run.expects.append(ex)
    return page


def nav_pages(root):
    import yaml

    class Loader(yaml.SafeLoader):
        pass

    Loader.add_multi_constructor("", lambda loader, suffix, node: None)
    Loader.add_multi_constructor("tag:yaml.org,2002:python/",
                                 lambda loader, suffix, node: None)
    with open(os.path.join(root, "mkdocs.yml"), encoding="utf-8") as f:
        cfg = yaml.load(f, Loader=Loader)
    out = []

    def walk(node):
        if isinstance(node, str):
            if node.endswith(".md") and "://" not in node:
                out.append(node)
        elif isinstance(node, list):
            for x in node:
                walk(x)
        elif isinstance(node, dict):
            for x in node.values():
                walk(x)

    walk(cfg.get("nav", []))
    return out


def load_pages(root, only=None):
    """The marked pages of the nav (in nav order). Raises MarkerError."""
    docs = os.path.join(root, "docs")
    nav = nav_pages(root)
    navset = set(nav)
    errors = []
    for dirpath, _dirs, files in os.walk(docs):
        for fn in files:
            if not fn.endswith(".md"):
                continue
            rel = os.path.relpath(os.path.join(dirpath, fn), docs)
            if rel in navset:
                continue
            with open(os.path.join(dirpath, fn), encoding="utf-8") as f:
                lines = f.read().splitlines()
            inside = _fenced_lines(lines)
            if any(MARKER.match(ln) for n, ln in enumerate(lines, 1) if n not in inside):
                errors.append(f"{rel}: doccheck marker on a page outside the mkdocs.yml nav")
    pages = []
    for rel in nav:
        path = os.path.join(docs, rel)
        if not os.path.exists(path):
            continue
        with open(path, encoding="utf-8") as f:
            text = f.read()
        try:
            p = parse_page(rel, text)
        except MarkerError as e:
            errors.append(str(e))
            continue
        if p is not None:
            pages.append(p)
    if errors:
        raise MarkerError("\n".join(errors))
    if only:
        want = [w.strip() for w in only.split(",") if w.strip()]
        known = {p.path: p for p in pages}
        missing = [w for w in want if w not in known]
        if missing:
            raise MarkerError(f"not a marked page of the nav: {', '.join(missing)}")
        pages = [known[w] for w in want]
    return pages


# ---------------------------------------------------------------------------
# Matching


def normalise(line, root_real=None):
    line = ANSI.sub("", line).rstrip()
    if root_real and root_real != WORKSPACE:
        line = line.replace(root_real, WORKSPACE)
    for _name, rx, rep in RULES:
        line = rx.sub(rep, line)
    return line


def _mask(line, mask):
    for rx, rep in MASKS.get(mask, []) if mask else []:
        line = rx.sub(rep, line)
    return line


def shown_regex(line):
    """The regex of one shown line: [...] is one bracket group, ... any text."""
    parts = re.split(r"(\[\.\.\.\]|\.\.\.)", line)
    rx = ""
    for p in parts:
        if p == "[...]":
            rx += r"\[[^\]]*\]"
        elif p == "...":
            rx += ".*"
        else:
            rx += re.escape(p)
    return re.compile(rx)


@dataclass
class Shown:
    text: str  # as on the page (for messages)
    line: int  # page line
    regex: object
    group: str
    gap: bool = False
    anyset: int = None
    mask: str = None


def shown_lines(run, root_real=None):
    out, setid = [], 0
    for ex in run.expects:
        for i, raw in enumerate(ex.body, 1):
            norm = _mask(normalise(raw, root_real), ex.mask)
            if norm.strip() == "" and not ex.exact:
                continue
            gap = norm.strip() == "..."
            s = Shown(raw, ex.line + i, shown_regex(norm), _group(norm), gap=gap, mask=ex.mask)
            if ex.anyorder and ex.anyorder[0] <= i <= ex.anyorder[1]:
                s.anyset = setid
            out.append(s)
        setid += 1
    return out


def _group(line):
    m = PROCESS.match(line)
    return m.group(1) if m else ""


def _nearest(s, actual):
    best, score = None, 0.0
    for a in actual:
        r = difflib.SequenceMatcher(None, s.text.strip(), a.strip()).ratio()
        if r > score:
            best, score = a, r
    return best


def match_excerpt(shown, actual):
    """None when the shown lines appear in order per process group, else a message."""
    groups = {}
    for s in shown:
        if not s.gap:
            groups.setdefault(s.group, []).append(s)
    for g, items in groups.items():
        lines = [a for a in actual if _group(a) == g]
        pos, k = 0, 0
        while k < len(items):
            s = items[k]
            if s.anyset is not None:
                block = [x for x in items[k:] if x.anyset == s.anyset]
                end = _match_set(block, lines, pos)
                if end is None:
                    return _miss(block[0], lines[pos:], "lines in any order: " +
                                 " | ".join(x.text.strip() for x in block))
                pos, k = end, k + len(block)
                continue
            hit = next((i for i in range(pos, len(lines))
                        if s.regex.fullmatch(_mask(lines[i], s.mask))), None)
            if hit is None:
                return _miss(s, lines[pos:] or lines)
            pos, k = hit + 1, k + 1
    return None


def _match_set(block, lines, pos):
    """Smallest end index after matching every line of `block` to a distinct line."""
    best = None
    for perm in itertools.permutations(block):
        ok, used, hi = True, set(), pos
        for s in perm:
            hit = next((i for i in range(pos, len(lines))
                        if i not in used and s.regex.fullmatch(_mask(lines[i], s.mask))), None)
            if hit is None:
                ok = False
                break
            used.add(hit)
            hi = max(hi, hit + 1)
        if ok and (best is None or hi < best):
            best = hi
    return best


def match_exact(shown, actual):
    """The whole output: every actual line matched, `...` lines are gaps."""
    def go(si, ai):
        if si == len(shown):
            return ai == len(actual)
        s = shown[si]
        if s.gap:
            return any(go(si + 1, j) for j in range(ai, len(actual) + 1))
        if s.anyset is not None:
            block = [x for x in shown[si:] if x.anyset == s.anyset]
            seg = actual[ai:ai + len(block)]
            if len(seg) < len(block):
                return False
            for perm in itertools.permutations(block):
                if all(x.regex.fullmatch(_mask(a, x.mask)) for x, a in zip(perm, seg)):
                    return go(si + len(block), ai + len(block))
            return False
        return ai < len(actual) and bool(s.regex.fullmatch(_mask(actual[ai], s.mask))) \
            and go(si + 1, ai + 1)

    if go(0, 0):
        return None
    for i, s in enumerate(shown):
        if s.gap:
            break
        if i >= len(actual) or not s.regex.fullmatch(_mask(actual[i], s.mask)):
            return _miss(s, actual[i:i + 1] or actual[-1:])
    if len(actual) != len(shown):
        return (f"exact: the page shows {len(shown)} lines, the run printed {len(actual)}; "
                f"first extra line: {actual[len(shown)] if len(actual) > len(shown) else '-'}")
    return "exact: the output does not match the shown lines"


def _miss(s, lines, what=None):
    near = _nearest(s, lines)
    return (f"line {s.line} not found{' (' + what + ')' if what else ''}: "
            f"{s.text.strip()}\n      nearest actual: {near.strip() if near else '(no output)'}")


def compare(run, output, root_real=None):
    actual = [normalise(a, root_real) for a in output]
    if not run.expects:
        return None
    shown = shown_lines(run, root_real)
    if run.expects[0].exact:
        while actual and not actual[0].strip():
            actual.pop(0)
        while actual and not actual[-1].strip():
            actual.pop()
        return match_exact(shown, actual)
    return match_excerpt(shown, [a for a in actual if a.strip()])


# ---------------------------------------------------------------------------
# The page session


def _logical_lines(body):
    out, cur = [], ""
    for ln in body:
        cur += ln + "\n"
        if not ln.endswith("\\"):
            out.append(cur.rstrip("\n"))
            cur = ""
    if cur:
        out.append(cur.rstrip("\n"))
    return out


def _parses_alone(cmd):
    return subprocess.run(["bash", "-n", "-c", cmd], stdin=subprocess.DEVNULL,
                          capture_output=True).returncode == 0


def _chunks(cmds):
    """The logical lines grouped into the smallest units that parse on their own, so
    that a compound command (if, for, a heredoc) runs whole and every unit before the
    last reports its own exit code."""
    out, cur = [], []
    for c in cmds:
        cur.append(c)
        if _parses_alone("\n".join(cur)):
            out.append("\n".join(cur))
            cur = []
    if cur:
        out.append("\n".join(cur))
    return out


def session_script(page, tag, root):
    """The bash script of one page: every block between marker lines."""
    out = ["exec 2>&1", "set +e",
           "[ -f /opt/ros/jazzy/setup.bash ] && source /opt/ros/jazzy/setup.bash",
           f"[ -f {WORKSPACE}/packages/install/setup.bash ] && "
           f"source {WORKSPACE}/packages/install/setup.bash",
           f"cd {shlex.quote(page.cwd)} || exit 97"]
    for k, st in enumerate(page.steps):
        if st.kind == "skip":
            continue
        if st.kind == "write":
            end = f"DOCCHECK_EOF_{tag}"
            out.append(f"cat > {shlex.quote(st.path)} <<'{end}'")
            out.extend(st.body)
            out.append(end)
            out.append(f"printf '\\n{tag} WROTE {k} rc=%d\\n' $?")
            continue
        out.append(f"printf '\\n{tag} BEGIN {k}\\n'")
        body = st.body
        if st.via == "dev":
            cmd = VIA_DEV.match(next(ln for ln in body if ln.strip()).strip()).group(1)
            body = [f"( cd {WORKSPACE} && {cmd} )"]
        cmds = [c for c in _logical_lines(body) if c.strip() and not c.strip().startswith("#")]
        cmds = _chunks(cmds)
        for i, c in enumerate(cmds):
            last = i == len(cmds) - 1
            if last and st.stop is not None:
                out += [f"__dc_last() {{\n{c}\n}}",
                        "set -m; __dc_last & __dc_pid=$!; set +m",
                        "__dc_n=0",
                        "while kill -0 $__dc_pid 2>/dev/null"
                        f" && [ $__dc_n -lt {int(st.stop * 10)} ];"
                        " do sleep 0.1; __dc_n=$((__dc_n + 1)); done",
                        "if kill -0 $__dc_pid 2>/dev/null; then",
                        f"  printf '\\n{tag} SIGINT {k}\\n'; kill -INT -- -$__dc_pid 2>/dev/null",
                        "  __dc_n=0",
                        "  while kill -0 $__dc_pid 2>/dev/null"
                        f" && [ $__dc_n -lt {STOP_GRACE * 10} ];"
                        " do sleep 0.1; __dc_n=$((__dc_n + 1)); done",
                        f"  kill -0 $__dc_pid 2>/dev/null && {{ printf '\\n{tag} SIGKILL {k}\\n';"
                        " kill -KILL -- -$__dc_pid; }",
                        "fi",
                        "wait $__dc_pid"]
            else:
                out.append(c)
            out.append("__dc_r=$?")
            if not last:
                out.append(f"[ $__dc_r -ne 0 ] && "
                           f"printf '\\n{tag} LINE {k} {i + 1} rc=%d\\n' $__dc_r")
        out.append(f"printf '\\n{tag} END {k} rc=%d\\n' $__dc_r")
    return "\n".join(out) + "\n"


def _port_free(port):
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    try:
        s.bind(("0.0.0.0", port))
        return True
    except OSError:
        return False
    finally:
        s.close()


def pick_port(base):
    for p in range(base, base + 200):
        if _port_free(p):
            return p
    raise RuntimeError(f"no free TCP port in {base}..{base + 199} for the RTI")


def _slug(rel):
    return rel[:-3].replace("/", "__")


def _move_contents(src, dst):
    n = 0
    if not os.path.isdir(src):
        return 0
    for name in os.listdir(src):
        os.makedirs(dst, exist_ok=True)
        shutil.move(os.path.join(src, name), os.path.join(dst, name))
        n += 1
    return n


class Isolation:
    """Empty packages/lf-analysis/ and lf-generated/ for one page, restored after it."""

    DIRS = ("lf-analysis", "lf-generated")

    def __init__(self, root, logdir):
        self.pk = os.path.join(root, "packages")
        self.logdir = logdir

    def __enter__(self):
        self.saved = {}
        for d in self.DIRS:
            n = _move_contents(os.path.join(self.pk, d), os.path.join(self.logdir, "saved", d))
            if n:
                self.saved[d] = n
                print(f"  moved {n} entries of packages/{d}/ to {self.logdir}/saved/{d}/ "
                      "for this page; they are moved back after it", flush=True)
            os.makedirs(os.path.join(self.pk, d), exist_ok=True)
        return self

    def __exit__(self, *exc):
        for d in self.DIRS:
            _move_contents(os.path.join(self.pk, d), os.path.join(self.logdir, "outputs", d))
            if d in self.saved:
                _move_contents(os.path.join(self.logdir, "saved", d), os.path.join(self.pk, d))
        return False


@dataclass
class BlockResult:
    output: list = field(default_factory=list)
    rc: int = None
    line_rcs: list = field(default_factory=list)
    sigint: bool = False
    sigkill: bool = False
    seconds: float = 0.0
    timeout: bool = False
    wrote: int = None


def parse_log(lines, tag):
    """Block results from a session log: {step index: BlockResult}."""
    res, cur = {}, None
    rx = re.compile(rf"^{re.escape(tag)} (BEGIN|END|LINE|SIGINT|SIGKILL|WROTE|TIME) (\d+)(.*)$")
    for ln in lines:
        m = rx.match(ln.rstrip("\n"))
        if not m:
            if cur is not None:
                cur.output.append(ln.rstrip("\n"))
            continue
        what, k, rest = m.group(1), int(m.group(2)), m.group(3)
        r = res.setdefault(k, BlockResult())
        if what == "BEGIN":
            cur = r
        elif what == "END":
            r.rc = int(re.search(r"rc=(-?\d+)", rest).group(1))
            cur = None
        elif what == "LINE":
            n, rc = re.match(r" (\d+) rc=(-?\d+)", rest).groups()
            r.line_rcs.append((int(n), int(rc)))
        elif what == "SIGINT":
            r.sigint = True
        elif what == "SIGKILL":
            r.sigkill = True
        elif what == "WROTE":
            r.wrote = int(re.search(r"rc=(-?\d+)", rest).group(1))
        elif what == "TIME":
            r.seconds = float(rest.strip())
    return res


def run_session(script_path, log_path, env, tag, page_timeout, block_timeout):
    """Run one page's script, write its log; return (log lines, timed-out step or None)."""
    proc = subprocess.Popen(["bash", "--noprofile", "--norc", script_path], env=env,
                            stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                            stderr=subprocess.STDOUT, start_new_session=True)
    q = queue.Queue()

    def reader():
        for raw in proc.stdout:
            q.put((time.monotonic(), raw.decode("utf-8", "replace")))
        q.put((time.monotonic(), None))

    threading.Thread(target=reader, daemon=True).start()
    lines, t0, begun, hung = [], time.monotonic(), None, None
    begin_rx = re.compile(rf"^{re.escape(tag)} (BEGIN|END) (\d+)")
    with open(log_path, "w", encoding="utf-8") as log:
        while True:
            try:
                t, ln = q.get(timeout=0.5)
            except queue.Empty:
                t, ln = time.monotonic(), ""
            if ln is None:
                break
            if ln:
                log.write(ln)
                log.flush()
                lines.append(ln)
                m = begin_rx.match(ln)
                if m and m.group(1) == "BEGIN":
                    begun = (int(m.group(2)), t)
                elif m:
                    k = int(m.group(2))
                    secs = t - begun[1] if begun and begun[0] == k else 0.0
                    lines.append(f"{tag} TIME {k} {secs:.1f}\n")
                    log.write(lines[-1])
                    begun = None
            now = time.monotonic()
            if begun and now - begun[1] > block_timeout:
                hung = (begun[0], f"block ran longer than {block_timeout} s")
            elif now - t0 > page_timeout:
                hung = (begun[0] if begun else None, f"page ran longer than {page_timeout} s")
            if hung:
                log.write(f"\n{tag} KILLED {hung[1]}\n")
                break
    _kill_session(proc.pid)
    proc.wait()
    return lines, hung


def _kill_session(sid):
    subprocess.run(["pkill", "-KILL", "-s", str(sid)], capture_output=True)


# ---------------------------------------------------------------------------
# Checking


def check_page(page, k, args, root, rematch=False):
    """Run (or re-read) one page; return a list of (ok, line) results."""
    logdir = os.path.join(args.logs, _slug(page.path))
    script_path = os.path.join(logdir, "session.sh")
    log_path = os.path.join(logdir, "session.log")
    tag = "@@doccheck-" + hashlib.sha256(page.path.encode()).hexdigest()[:10]
    root_real = os.path.realpath(root)
    hung = None
    if rematch:
        if not os.path.exists(log_path):
            return [(False, f"FAIL {page.path}: no recorded log {log_path}")]
        with open(log_path, encoding="utf-8") as f:
            lines = f.readlines()
        m = re.search(rf"{re.escape(tag)} KILLED (.*)", "".join(lines))
        if m:
            hung = (None, m.group(1))
    else:
        shutil.rmtree(logdir, ignore_errors=True)
        os.makedirs(logdir)
        with open(script_path, "w", encoding="utf-8") as f:
            f.write(session_script(page, tag, root))
        domain = args.domain_base + k
        port = pick_port(args.rti_port_base + 10 * k)
        env = dict(os.environ, ROS_DOMAIN_ID=str(domain), RTI_PORT=str(port),
                   ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST", PYTHONUNBUFFERED="1")
        print(f"page {page.path}: ROS_DOMAIN_ID {domain}, RTI_PORT {port}, log {log_path}",
              flush=True)
        with Isolation(root, logdir):
            lines, hung = run_session(script_path, log_path, env, tag,
                                      args.page_timeout, args.block_timeout)
    results = parse_log(lines, tag)
    out = []
    stopped_page = False
    for idx, st in enumerate(page.steps):
        where = f"{page.path}:{st.line}"
        if st.kind == "skip":
            out.append((True, f"SKIP {where}: reason={st.reason}"))
            continue
        r = results.get(idx)
        if stopped_page or r is None or (st.kind == "run" and r.rc is None):
            why = hung[1] if hung and (hung[0] in (idx, None) or r is not None) else "not reached"
            if not stopped_page:
                out.append((False, f"FAIL {where}: {st.kind} block did not finish ({why})"))
                stopped_page = True
            else:
                out.append((False, f"FAIL {where}: not run, an earlier block of the page failed "
                                   "to finish"))
            continue
        if st.kind == "write":
            ok = r.wrote == 0
            out.append((ok, f"{'PASS' if ok else 'FAIL'} {where}: write {st.path}"
                            f"{'' if ok else f' failed (rc {r.wrote})'}"))
            continue
        problems = []
        for n, rc in r.line_rcs:
            problems.append(f"line {n} of the block exited {rc}")
        if r.sigint:
            if r.rc not in STOPPED_RC:
                problems.append(f"stopped with SIGINT after {st.stop:g} s, then exited {r.rc}")
            if r.sigkill:
                problems.append(f"did not exit within {STOP_GRACE} s of SIGINT, killed")
        elif r.rc != st.rc:
            problems.append(f"exit code {r.rc}, expected {st.rc}")
        if not problems:
            msg = compare(st, r.output, root_real)
            if msg:
                problems.append(msg)
        how = f"rc {r.rc}{', stopped' if r.sigint else ''}, {r.seconds:.1f} s"
        if problems:
            out.append((False, f"FAIL {where} ({how}): " + "; ".join(problems)))
        else:
            n = sum(1 for s in shown_lines(st, root_real) if not s.gap)
            out.append((True, f"PASS {where} ({how}): "
                              + (f"{n} shown lines matched" if st.expects else "no output shown")))
    return out


def run_image(args, argv):
    """--image: run this script inside one dev container of the image."""
    ident = hashlib.sha256(f"{ROOT}{os.getpid()}".encode()).hexdigest()[:10]
    image_id = subprocess.run(["docker", "image", "inspect", "--format", "{{.Id}}", args.image],
                              capture_output=True, text=True).stdout.strip()
    if not image_id:
        print(f"FAIL setup: image {args.image} is not present locally", flush=True)
        return 2
    os.makedirs(args.logs, exist_ok=True)
    override = os.path.join(args.logs, f"compose-override-{ident}.yml")
    with open(override, "w", encoding="utf-8") as f:
        f.write("# Written by scripts/docs_check.py --image: run this image, never build or pull.\n"
                f"services:\n  dev:\n    image: \"{image_id}\"\n    build: !reset null\n"
                "    pull_policy: never\n")
    inner = [a for a in argv if a not in ("--image", args.image)]
    logs_in = os.path.join(WORKSPACE, os.path.relpath(os.path.abspath(args.logs), ROOT))
    cmd = ["docker", "compose", "-p", f"doccheck-{ident}", "-f",
           os.path.join(ROOT, "docker-compose.yml"), "-f", override, "run", "--rm", "-T",
           "-e", f"ROS_DOMAIN_ID={args.domain_base}", "dev",
           "python3", f"{WORKSPACE}/scripts/docs_check.py", *inner, "--logs", logs_in]
    print(f"image: {args.image} id={image_id}", flush=True)
    try:
        return subprocess.run(cmd).returncode
    finally:
        subprocess.run(["docker", "compose", "-p", f"doccheck-{ident}", "-f",
                        os.path.join(ROOT, "docker-compose.yml"), "down", "-v"],
                       capture_output=True)


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter,
                                 epilog="\n\n".join(__doc__.split("\n\n")[1:]))
    ap.add_argument("--pages", help="comma-separated pages (paths under docs/)")
    ap.add_argument("--lint", action="store_true", help="parse the markers only")
    ap.add_argument("--rematch", action="store_true", help="compare the recorded logs again")
    ap.add_argument("--image", help="run in one dev container of this image")
    ap.add_argument("--logs", default=os.path.join(ROOT, "output", "docs-check"))
    ap.add_argument("--domain-base", type=int,
                    default=int(os.environ.get("ROS_DOMAIN_ID") or 80),
                    help="ROS_DOMAIN_ID of the first page (default $ROS_DOMAIN_ID, else 80)")
    ap.add_argument("--rti-port-base", type=int, default=15045)
    ap.add_argument("--block-timeout", type=int, default=BLOCK_TIMEOUT)
    ap.add_argument("--page-timeout", type=int, default=PAGE_TIMEOUT)
    args = ap.parse_args(argv)
    try:
        pages = load_pages(ROOT, args.pages)
    except MarkerError as e:
        for ln in str(e).splitlines():
            print(f"FAIL markers: {ln}")
        return 2
    if args.lint:
        runs = sum(1 for p in pages for s in p.steps if s.kind == "run")
        skips = sum(1 for p in pages for s in p.steps if s.kind == "skip")
        shown = sum(len(e.body) for p in pages for s in p.steps for e in s.expects)
        print(f"PASS markers: {len(pages)} marked pages, {runs} run blocks, {skips} skipped, "
              f"{shown} shown output lines")
        return 0
    if args.image:
        return run_image(args, argv)
    if not pages:
        print("SUMMARY: FAIL (no marked page)")
        return 1
    if args.domain_base + len(pages) - 1 > 232:
        print(f"FAIL setup: ROS_DOMAIN_ID {args.domain_base} + {len(pages)} pages exceeds 232")
        return 2
    if not args.rematch and os.path.realpath(WORKSPACE) != os.path.realpath(ROOT):
        print(f"FAIL setup: the pages run in {WORKSPACE}, but this checkout is {ROOT}: run "
              f"inside the dev container, or link {WORKSPACE} to the checkout")
        return 2
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(143))
    failed, passed, skipped = [], 0, 0
    for k, page in enumerate(pages):
        for ok, line in check_page(page, k, args, ROOT, rematch=args.rematch):
            print(line, flush=True)
            if not ok:
                failed.append(line.split(" ")[1].rstrip(":"))
            elif line.startswith("SKIP"):
                skipped += 1
            else:
                passed += 1
    if failed:
        print(f"SUMMARY: FAIL ({len(failed)} failed: {' '.join(failed)}; {passed} passed, "
              f"{skipped} skipped, {len(pages)} pages)")
        return 1
    print(f"SUMMARY: PASS ({passed} blocks, {skipped} skipped, {len(pages)} pages)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
