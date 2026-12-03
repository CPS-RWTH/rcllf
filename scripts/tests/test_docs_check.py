# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
"""scripts/docs_check.py: marker parser, matcher and page session."""

import importlib.util
import os
import re

import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
FIXTURES = os.path.join(os.path.dirname(os.path.abspath(__file__)), "fixtures", "docs_check")
_spec = importlib.util.spec_from_file_location("docs_check",
                                               os.path.join(ROOT, "scripts", "docs_check.py"))
D = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(D)


def _page(text):
    return D.parse_page("p.md", text)


def _run(body, *expects):
    st = D.Step("run", 1, body=body)
    for n, (lines, kw) in enumerate(expects):
        st.expects.append(D.Expect(10 * (n + 1), lines, **kw))
    return st


# --------------------------------------------------------------------------- parser

PAGE = """# T

<!-- doccheck page cwd=/workspace/packages -->

<!-- doccheck run stop=3 -->

```bash
echo a
```

<!-- doccheck expect anyorder=1-2 -->

```text
a
b
```

1. In a list:

    <!-- doccheck skip reason=host -->

    ```bash
    docker compose build dev
    ```

<!-- doccheck write path=x.yaml -->

```yaml
k: 1
```
"""


def test_parser_reads_every_marker_kind():
    p = _page(PAGE)
    assert p.cwd == "/workspace/packages"
    kinds = [(s.kind, s.line) for s in p.steps]
    assert kinds == [("run", 7), ("skip", 22), ("write", 28)]
    run = p.steps[0]
    assert run.stop == 3 and run.body == ["echo a"]
    assert run.expects[0].anyorder == (1, 2) and run.expects[0].body == ["a", "b"]
    assert p.steps[1].reason == "host" and p.steps[1].body == ["docker compose build dev"]
    assert p.steps[2].path == "x.yaml" and p.steps[2].body == ["k: 1"]


def test_unmarked_page_is_not_checked():
    assert _page("# T\n\n```bash\nls\n```\n") is None


@pytest.mark.parametrize("text, message", [
    # Rule 2a: on a marked page every bash fence is run or skip.
    ("<!-- doccheck page -->\n\n```bash\nls\n```\n", "bash fence without a doccheck run"),
    # The blank line after a marker is mandatory (MkDocs wraps the fence in <p>).
    ("<!-- doccheck page -->\n\n<!-- doccheck run -->\n```bash\nls\n```\n",
     "a blank line must follow the marker"),
    ("<!-- doccheck page -->\n\n<!-- doccheck skip -->\n\n```bash\nls\n```\n",
     "skip needs reason="),
    ("<!-- doccheck page -->\n\n<!-- doccheck expect -->\n\n```text\nx\n```\n",
     "expect without a run block"),
    ("<!-- doccheck page -->\n\n<!-- doccheck run -->\n\n```bash\nls\n```\n\n"
     "<!-- doccheck expect mask=nope -->\n\n```text\nx\n```\n", "unknown mask 'nope'"),
    ("<!-- doccheck page -->\n\n<!-- doccheck run -->\n\n```text\nls\n```\n",
     "doccheck run needs a bash fence"),
    ("<!-- doccheck page -->\n\n<!-- doccheck run via=dev -->\n\n```bash\nros2 launch x y\n```\n",
     "via=dev needs one"),
    ("# T\n\n<!-- doccheck run -->\n\n```bash\nls\n```\n", "without <!-- doccheck page -->"),
    ("<!-- doccheck page -->\n\n<!-- doccheck run colour=red -->\n\n```bash\nls\n```\n",
     "takes no colour"),
])
def test_parser_refuses(text, message):
    with pytest.raises(D.MarkerError, match=re.escape(message)):
        _page(text)


def test_marker_in_a_fence_is_text():
    # A page may show the markup itself inside a fence.
    text = "# T\n\n```text\n<!-- doccheck run -->\n```\n"
    assert _page(text) is None


def test_the_real_docs_markers_parse():
    pages = D.load_pages(ROOT)
    assert "getting-started/index.md" in [p.path for p in pages]


# --------------------------------------------------------------------------- matcher

def test_rules_mask_the_measured_fields():
    # Spec worked example (configure-execution step 2).
    shown = ("[T-1] ---- Start execution on Fri Nov 27 10:11:02 2026 ---- plus 999320026"
             " nanoseconds")
    actual = ("[T-1] ---- Start execution on Tue Dec 01 13:00:37 2026 ---- plus 389978024"
              " nanoseconds")
    assert D.normalise(shown) == D.normalise(actual)
    assert D.normalise("[x] [INFO] [1796130037.390998055] [n]: hi") == \
        "[x] [INFO] [<stamp>] [n]: hi"
    assert D.normalise("Elapsed physical time (in nsec): 3,000,728,241").endswith("<n>")
    # A claim stays unmasked.
    assert D.normalise("Elapsed logical time (in nsec): 3,000,000,000").endswith("3,000,000,000")


def test_elisions():
    rx = D.shown_regex("[B-1] [INFO] [...] [n]: edge 0 (d = 0 ns, ...")
    assert rx.fullmatch("[B-1] [INFO] [<stamp>] [n]: edge 0 (d = 0 ns, k = 1)")
    assert not rx.fullmatch("[B-1] [INFO] [<stamp>] [n]: edge 1 (d = 0 ns, k = 1)")
    assert D.shown_regex("a (sha256 ...)").fullmatch("a (sha256 ab12)")


def test_excerpt_keeps_order_within_a_process_only():
    st = _run(["echo"], (["[p-1] one", "[s-2] two", "[p-1] three"], {}))
    actual = ["[s-2] two", "[p-1] one", "noise", "[p-1] three"]
    assert D.compare(st, actual) is None
    st = _run(["echo"], (["[p-1] three", "[p-1] one"], {}))
    msg = D.compare(st, actual)
    assert msg and "not found: [p-1] one" in msg


def test_anyorder_range():
    lines = ["[B-1] start", "[B-1] sub", "[B-1] timer", "[B-1] end"]
    st = _run(["x"], (lines, {"anyorder": (2, 3)}))
    assert D.compare(st, ["[B-1] start", "[B-1] timer", "[B-1] sub", "[B-1] end"]) is None
    st = _run(["x"], (lines, {}))
    assert D.compare(st, ["[B-1] start", "[B-1] timer", "[B-1] sub", "[B-1] end"])


def test_exact_with_gap_and_several_fences():
    st = _run(["ls; cat f"], (["a.yaml", "b.yaml"], {"exact": True}),
              (["k: 1", "..."], {"exact": True}))
    assert D.compare(st, ["", "a.yaml", "b.yaml", "k: 1", "more", ""]) is None
    assert D.compare(st, ["a.yaml", "c.yaml", "k: 1"])
    st = _run(["ls"], (["a.yaml"], {"exact": True}))
    assert "exact" in D.compare(st, ["a.yaml", "b.yaml"])


def test_fanin_mask_applies_only_where_named():
    shown = ['[s-3] gg_rx {"i":0,"pub":"b","seq":0,"steady_ns":1}']
    actual = ['[s-3] gg_rx {"i":0,"pub":"a","seq":10,"steady_ns":9}']
    assert D.compare(_run(["x"], (shown, {"mask": "fanin-order"})), actual) is None
    assert D.compare(_run(["x"], (shown, {})), actual)


# ----------------------------------------------------- recorded run (real session log)

def _fixture_steps():
    """The Quickstart steps 2 and 3 as marked on the page, with the recorded log."""
    page = next(p for p in D.load_pages(ROOT) if p.path == "getting-started/index.md")
    runs = [s for s in page.steps if s.kind == "run" and s.expects]
    with open(os.path.join(FIXTURES, "quickstart-steps-2-3.log"), encoding="utf-8") as f:
        lines = f.readlines()
    res = D.parse_log(lines, "@@doccheck-404211ee40")
    return runs[0], runs[1], res[3], res[4]


def test_recorded_quickstart_run_matches_the_page():
    plain, rcllf, r_plain, r_rcllf = _fixture_steps()
    assert r_plain.sigint and r_plain.rc == 0
    assert r_rcllf.sigint and r_rcllf.rc in D.STOPPED_RC
    assert D.compare(plain, r_plain.output) is None
    assert D.compare(rcllf, r_rcllf.output) is None


def test_recorded_run_fails_on_a_changed_shown_value():
    # Falsification: one wrong value on the page fails with that line.
    _plain, rcllf, _r, r_rcllf = _fixture_steps()
    ex = rcllf.expects[0]
    i = next(i for i, ln in enumerate(ex.body) if "take_mode=skip" in ln)
    ex.body[i] = ex.body[i].replace("take_mode=skip", "take_mode=block")
    msg = D.compare(rcllf, r_rcllf.output)
    assert msg and "take_mode=block" in msg and "nearest actual" in msg
    assert "take_mode=skip" in msg.split("nearest actual")[1]


# --------------------------------------------------------------------------- session

def _session(tmp_path, steps, timeout=60):
    page = D.Page("t.md", cwd=str(tmp_path), steps=steps)
    script = tmp_path / "s.sh"
    script.write_text(D.session_script(page, "@@T", ROOT))
    lines, hung = D.run_session(str(script), str(tmp_path / "s.log"), dict(os.environ), "@@T",
                                timeout, timeout)
    return D.parse_log(lines, "@@T"), hung


def test_session_keeps_shell_state_and_records_exit_codes(tmp_path):
    steps = [D.Step("run", 1, body=["export FOO=bar", "mkdir d && cd d"]),
             D.Step("write", 2, body=["k: 1"], path="f.yaml"),
             D.Step("run", 3, body=["echo $FOO; cat f.yaml", "false"], rc=1),
             D.Step("run", 4, body=["false", "echo after"])]
    res, hung = _session(tmp_path, steps)
    assert hung is None
    assert res[0].rc == 0 and res[1].wrote == 0
    assert "bar" in res[2].output and "k: 1" in res[2].output and res[2].rc == 1
    # A failing line that is not the last is reported, as a reader would see it.
    assert res[3].line_rcs == [(1, 1)] and res[3].rc == 0


def test_a_failure_before_a_compound_command_is_reported(tmp_path):
    body = ["false", "if true; then", "  echo in-if", "fi"]
    res, _ = _session(tmp_path, [D.Step("run", 1, body=body)])
    assert res[0].line_rcs == [(1, 1)] and res[0].rc == 0
    assert "in-if" in res[0].output


def test_stop_sends_sigint_to_the_last_line(tmp_path):
    body = ["echo first", "trap 'echo got-int; exit 0' INT; while true; do sleep 0.1; done"]
    res, _ = _session(tmp_path, [D.Step("run", 1, body=body, stop=1)])
    assert res[0].sigint and not res[0].sigkill
    assert "got-int" in res[0].output and res[0].rc == 0


def test_a_hanging_block_is_killed(tmp_path):
    res, hung = _session(tmp_path, [D.Step("run", 1, body=["sleep 600"])], timeout=2)
    assert hung and hung[0] == 0 and "longer than 2 s" in hung[1]
    assert res[0].rc is None


def test_rti_port_moves_past_a_taken_one():
    import socket
    s = socket.socket()
    s.bind(("0.0.0.0", 0))
    s.listen()
    taken = s.getsockname()[1]
    try:
        assert D.pick_port(taken) > taken
    finally:
        s.close()


def test_isolation_moves_and_restores(tmp_path):
    pk = tmp_path / "packages"
    (pk / "lf-analysis" / "mine").mkdir(parents=True)
    logs = tmp_path / "logs"
    with D.Isolation(str(tmp_path), str(logs)):
        assert os.listdir(pk / "lf-analysis") == []
        (pk / "lf-analysis" / "page").mkdir()
    assert os.listdir(pk / "lf-analysis") == ["mine"]
    assert os.listdir(logs / "outputs" / "lf-analysis") == ["page"]
