# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
"""Endpoints in a template base class, analysed through a concrete copy.

``class Echo : public EchoBase<std_msgs::msg::Int32>`` with the timer, the
publishers and the subscription in ``EchoBase``. Before the fix the node had no
endpoints (``[] == ['in']``) and an RCLLF-H015 fact refused it; the forms the copy
cannot express still carry that fact, now with the reason.

The real-source cases compare the analysis of ``packages/src/fixtures/template_base_fixture``
with the fixtures recorded from a ``colcon lf-analyze`` run
(``tests/fixtures/template_base/README.md``).
"""

from __future__ import annotations

import dataclasses
import json
from pathlib import Path

import pytest

pytest.importorskip("clang.cindex", reason="libclang not available")

from .ros_env import requires_ros_headers  # noqa: E402

pytestmark = requires_ros_headers("template base analysis")

_REPO = Path(__file__).resolve().parents[3]
_FIXTURES = Path(__file__).resolve().parent / "fixtures" / "template_base"
_PKG = _REPO / "packages" / "src" / "fixtures" / "template_base_fixture"

_HEAD = (
    "#include <functional>\n#include <memory>\n#include <chrono>\n#include <string>\n"
    "#include \"rclcpp/rclcpp.hpp\"\n#include \"std_msgs/msg/int32.hpp\"\n"
    "using Int32 = std_msgs::msg::Int32;\n"
)

# The reviewer's form: every endpoint in the template base.
_ECHO = """
namespace o2_adv {
template<typename MsgT>
class EchoBase : public rclcpp::Node {
public:
  explicit EchoBase(const std::string & n) : Node(n) {
    pub_ = this->template create_publisher<MsgT>("out", 10);
    sub_ = this->template create_subscription<MsgT>("in", 10,
      std::bind(&EchoBase::on_in, this, std::placeholders::_1));
    timer_ = this->create_wall_timer(std::chrono::milliseconds(100),
      std::bind(&EchoBase<MsgT>::tick, this));
  }
private:
  void on_in(typename MsgT::ConstSharedPtr m) { MsgT o; o.data = m->data * 2; pub_->publish(o); }
  void tick() { MsgT o; o.data = count_++; pub_->publish(o); }
  typename rclcpp::Publisher<MsgT>::SharedPtr pub_;
  typename rclcpp::Subscription<MsgT>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  int count_ = 0;
};
CLASS_ECHO
}  // namespace o2_adv
int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<NODE>());
}
"""
_ECHO_CLASS = """class Echo : public EchoBase<Int32> {
public:
  Echo() : EchoBase("echo") {}
};"""


def _source(body: str = _ECHO, cls: str = _ECHO_CLASS, node: str = "o2_adv::Echo") -> str:
    return _HEAD + body.replace("CLASS_ECHO", cls).replace("NODE", node)


def _parse(tmp_path: Path, name: str, text: str):
    from colcon_lf.node_analysis.clang_parser import clear_parse_node_cache, parse_node

    clear_parse_node_cache()
    cpp = tmp_path / name
    cpp.write_text(text, encoding="utf-8")
    return parse_node(cpp, workspace_root=tmp_path)


def test_endpoints_in_template_base_are_extracted_with_the_argument(tmp_path: Path):
    # Before: assert [] == ['in'] (the template constructor was not walked).
    info = _parse(tmp_path, "echo.cpp", _source())
    assert info.class_name == "Echo"
    assert [(s.topic, s.message_type, s.callback) for s in info.subscribers] == [
        ("in", "std_msgs::msg::Int32", "on_in")]
    assert [(p.topic, p.message_type, p.member_variable) for p in info.publishers] == [
        ("out", "std_msgs::msg::Int32", "pub_")]
    assert [(t.period_ms, t.callback) for t in info.timers] == [(100.0, "tick")]
    assert {c.name: c.publishers_used for c in info.callbacks} == {
        "on_in": ["out"], "tick": ["out"]}
    assert info.base_classes_merged == ["EchoBase<Int32>"]
    assert not info.template_base_endpoints
    blob = json.dumps(dataclasses.asdict(info), default=str)
    assert "rcllf_mono" not in blob, "the copy's class name leaked into the analysis"


def test_node_in_another_namespace_names_the_template_qualified(tmp_path: Path):
    cls = ("}\nnamespace other {\nclass Echo : public o2_adv::EchoBase<Int32> {\npublic:\n"
           "  Echo() : o2_adv::EchoBase<Int32>(\"echo\") {}\n};")
    info = _parse(tmp_path, "other.cpp",
                  _source(cls=cls, node="other::Echo").replace(
                      "}  // namespace o2_adv", "}  // namespace other"))
    assert [s.topic for s in info.subscribers] == ["in"]
    assert [p.topic for p in info.publishers] == ["out"]
    assert not info.template_base_endpoints


def test_in_memory_edit_keeps_every_line_number(tmp_path: Path):
    import clang.cindex as cindex

    from colcon_lf.node_analysis import clang_parser as cp
    from colcon_lf.node_analysis.template_bases import plan_substitution

    cpp = tmp_path / "lines.cpp"
    cpp.write_text(_source(), encoding="utf-8")
    flags = cp._load_include_flags(cpp, tmp_path)
    tu = cindex.Index.create().parse(
        str(cpp), args=flags, options=cindex.TranslationUnit.PARSE_DETAILED_PROCESSING_RECORD)
    node = cp._find_node_class(tu)
    bases, templates = cp._class_family(node)
    assert [t.spelling for t in templates] == ["EchoBase"]
    plan = plan_substitution(node, bases, cp._preorder(tu))
    assert plan.refused == {}
    (name, text), = plan.unsaved
    assert Path(name).resolve() == cpp.resolve()
    original = cpp.read_text(encoding="utf-8")
    assert text.count("\n") == original.count("\n")
    copy_line = next(ln for ln in text.splitlines() if "rcllf_mono_EchoBase_0" in ln)
    assert "std_msgs::msg::Int32" in copy_line and "MsgT" not in copy_line


_BASE_HEAD = ("template<typename MsgT>\nclass EchoBase : public rclcpp::Node {\npublic:\n"
              "  explicit EchoBase(const std::string & n) : Node(n) {")
_TICK = "  void tick() { MsgT o; o.data = count_++; pub_->publish(o); }"
_CLASS_AT = "class Echo : public"

# form -> (edits on the whole source, the reason recorded on the H015 fact)
_REFUSED = {
    "value parameter": (
        [("template<typename MsgT>", "template<typename MsgT, int N>"),
         ("EchoBase<MsgT>::tick", "EchoBase::tick"),
         ("EchoBase<Int32>", "EchoBase<Int32, 3>")],
        "template parameter 'N' is a value, not a type"),
    "template template parameter": (
        [("template<typename MsgT>",
          "template<typename MsgT, template<typename> class P = std::shared_ptr>"),
         ("EchoBase<MsgT>::tick", "EchoBase::tick")],
        "template parameter 'P' is itself a template"),
    "parameter pack": (
        [("template<typename MsgT>", "template<typename MsgT, typename... Extra>"),
         ("EchoBase<MsgT>::tick", "EchoBase::tick")],
        "it has a parameter pack"),
    "member defined outside the class": (
        [(_TICK, "  void tick();"),
         (_CLASS_AT, "template<typename MsgT> void EchoBase<MsgT>::tick() "
          "{ MsgT o; o.data = count_++; pub_->publish(o); }\n" + _CLASS_AT)],
        "member 'tick' is defined outside the class body"),
    "template base of its own": (
        [(_BASE_HEAD,
          "template<typename M> class Mid : public rclcpp::Node {\npublic:\n"
          "  explicit Mid(const std::string & n) : Node(n) {}\n};\n"
          "template<typename MsgT>\nclass EchoBase : public Mid<MsgT> {\npublic:\n"
          "  explicit EchoBase(const std::string & n) : Mid<MsgT>(n) {")],
        "its own base 'Mid<MsgT>' is a template or depends on a template parameter"),
    "explicit specialisation": (
        [(_CLASS_AT, "template<> class EchoBase<int> : public rclcpp::Node "
          "{ public: explicit EchoBase(const std::string & n) : Node(n) {} };\n" + _CLASS_AT)],
        "it has partial or explicit specialisations"),
}


@pytest.mark.parametrize("form", sorted(_REFUSED))
def test_forms_the_copy_cannot_express_keep_h015_with_the_reason(tmp_path: Path, form: str):
    edits, reason = _REFUSED[form]
    text = _source()
    for old, new in edits:
        assert text.count(old) == 1, old
        text = text.replace(old, new)
    info = _parse(tmp_path, "refused.cpp", text)
    assert info.class_name == "Echo"
    assert [(f["base"], f["reason"]) for f in info.template_base_endpoints] == [
        ("EchoBase", reason)]
    assert info.subscribers == []
    assert info.parse_warnings == []


def test_copy_that_does_not_compile_falls_back_to_h015(tmp_path: Path):
    # The argument is declared only inside the node's namespace block, after the
    # place the copy goes (before that block, in the template's namespace).
    cls = ("}\nnamespace other {\nusing Local = std_msgs::msg::Int32;\n"
           "class Echo : public o2_adv::EchoBase<other::Local> {\npublic:\n"
           "  Echo() : o2_adv::EchoBase<other::Local>(\"echo\") {}\n};")
    info = _parse(tmp_path, "late.cpp", _source(cls=cls, node="other::Echo").replace(
        "}  // namespace o2_adv", "}  // namespace other"))
    assert [f["base"] for f in info.template_base_endpoints] == ["EchoBase"]
    assert info.template_base_endpoints[0]["reason"].startswith(
        "its concrete copy does not compile (")


def test_h015_message_names_the_reason():
    from types import SimpleNamespace

    from colcon_lf.features.modules.template_base_endpoints import detect

    node = SimpleNamespace(template_base_endpoints=[{
        "base": "ScaledBase", "calls": "create_publisher",
        "reason": "template parameter 'kScale' is a value, not a type"}])
    ctx = SimpleNamespace(graph=SimpleNamespace(nodes={"tb_scaled": node}))
    (diag,) = detect(ctx)
    assert diag.message == (
        "node 'tb_scaled' inherits endpoint-creating code from template base ScaledBase "
        "(create_publisher), which cannot be analysed: template parameter 'kScale' is a "
        "value, not a type. Give the template type parameters only and define its members "
        "in the class body, or use a non-template base")


_RECORDED_FIELDS = ("class_name", "base_class", "base_classes_merged", "template_base_endpoints",
                    "publishers", "subscribers", "timers", "callbacks")


@pytest.mark.parametrize("source,fixture", [
    ("tb_echo.cpp", "tb_echo_node.json"),
    ("tb_scaled.cpp", "tb_scaled_node.json"),
])
def test_fixture_package_matches_the_recorded_analysis(source: str, fixture: str):
    from colcon_lf.node_analysis.clang_parser import clear_parse_node_cache, parse_node

    clear_parse_node_cache()
    info = parse_node(_PKG / "src" / source, workspace_root=_REPO / "packages")
    got = json.loads(json.dumps(
        {k: dataclasses.asdict(info)[k] for k in _RECORDED_FIELDS}, default=str))
    want = json.loads((_FIXTURES / fixture).read_text(encoding="utf-8"))
    assert got == want
