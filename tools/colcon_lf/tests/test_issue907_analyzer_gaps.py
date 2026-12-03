# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
"""Analyzer gaps from the v0.1.0 confirmation check.

The node sources are the probe package that reproduced each gap in the dev
container (``colcon lf-analyze --package probe907``). Each test names what the
analysis gave before the fix.
"""

from __future__ import annotations

from pathlib import Path
from types import SimpleNamespace

import pytest

from .ros_env import requires_ros_headers

_HEAD = (
    "#include <chrono>\n#include <memory>\n"
    "#include \"rclcpp/rclcpp.hpp\"\n#include \"std_msgs/msg/int32.hpp\"\n"
    "#include \"example_interfaces/srv/add_two_ints.hpp\"\n"
    "using Int32 = std_msgs::msg::Int32;\n"
    "using AddTwoInts = example_interfaces::srv::AddTwoInts;\n"
    "using namespace std::chrono_literals;\n"
)


def _parse(path: Path, root: Path):
    pytest.importorskip("clang.cindex", reason="libclang not available")
    from colcon_lf.node_analysis.clang_parser import clear_parse_node_cache, parse_node

    clear_parse_node_cache()
    return parse_node(path, workspace_root=root)


def _write(tmp_path: Path, name: str, body: str) -> Path:
    cpp = tmp_path / name
    cpp.write_text(_HEAD + body, encoding="utf-8")
    return cpp


def _detect(module, node_key: str, info):
    ctx = SimpleNamespace(graph=SimpleNamespace(nodes={node_key: info}))
    return module.detect(ctx)


_LAMBDA_SRV = """
class LambdaSrv : public rclcpp::Node {
public:
  LambdaSrv() : Node("lambda_srv") {
    client_ = create_client<AddTwoInts>("downstream");
    srv_ = create_service<AddTwoInts>("upstream",
      [this](const std::shared_ptr<AddTwoInts::Request> req,
             std::shared_ptr<AddTwoInts::Response> resp) {
        auto fwd = std::make_shared<AddTwoInts::Request>();
        fwd->a = req->a; fwd->b = req->b;
        client_->async_send_request(fwd);
        resp->sum = req->a + req->b;
      });
  }
private:
  rclcpp::Client<AddTwoInts>::SharedPtr client_;
  rclcpp::Service<AddTwoInts>::SharedPtr srv_;
};
int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LambdaSrv>());
}
"""


@requires_ros_headers("lambda service handler")
def test_lambda_service_handler_is_named_and_refused_h012(tmp_path: Path):
    # Before: service_servers [('upstream', 'operator->')], no callback for the
    # lambda, so RCLLF-H012 found nothing to refuse.
    from colcon_lf.features.modules import request_from_service_callback as m

    info = _parse(_write(tmp_path, "lambda_srv.cpp", _LAMBDA_SRV), tmp_path)
    assert [(s.service_name, s.callback) for s in info.service_servers] == [
        ("upstream", "lambda_service_0")]
    [cb] = [c for c in info.callbacks if c.name == "lambda_service_0"]
    assert cb.service_clients_used == ["downstream"]
    [diag] = _detect(m, "lambda_srv", info)
    assert diag.code == "RCLLF-H012" and diag.topic == "downstream"
    assert "callback 'lambda_service_0' (the handler of service 'upstream')" in diag.message


_LAMBDA_LATE = """
class LambdaLate : public rclcpp::Node {
public:
  LambdaLate() : Node("lambda_late") {
    pub_ = create_publisher<Int32>("late_out", 10);
    timer_ = create_wall_timer(100ms, [this]() {
      if (!sub_) {
        sub_ = create_subscription<Int32>("late_in", 10,
          [this](Int32::ConstSharedPtr m) { Int32 o; o.data = m->data + 1; pub_->publish(o); });
      }
    });
  }
private:
  rclcpp::Publisher<Int32>::SharedPtr pub_;
  rclcpp::Subscription<Int32>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LambdaLate>());
}
"""


@requires_ros_headers("late subscription in a timer lambda")
def test_subscription_created_in_timer_lambda_is_h013(tmp_path: Path):
    # Before: unbound_endpoints [] and no subscriber: 'late_in' vanished silently.
    from colcon_lf.features.modules import endpoint_created_in_callback as m

    info = _parse(_write(tmp_path, "lambda_late.cpp", _LAMBDA_LATE), tmp_path)
    assert info.subscribers == []
    assert info.unbound_endpoints == [{
        "kind": "subscription",
        "topic": "late_in",
        "method": "constructor, create_wall_timer callback lambda at lambda_late.cpp:14",
        "callback": "lambda at lambda_late.cpp:17",
    }]
    [diag] = _detect(m, "lambda_late", info)
    assert diag.code == "RCLLF-H013" and diag.topic == "late_in"


_HELPER_FROM_LAMBDA = """
class Helper : public rclcpp::Node {
public:
  Helper() : Node("helper") {
    timer_ = create_wall_timer(100ms, [this]() { subscribe_late(); });
  }
private:
  void subscribe_late() {
    sub_ = create_subscription<Int32>("late_in", 10, [](Int32::ConstSharedPtr) {});
  }
  rclcpp::Subscription<Int32>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Helper>());
}
"""


@requires_ros_headers("helper called from a timer lambda")
def test_helper_called_only_from_timer_lambda_is_not_setup_scope(tmp_path: Path):
    # Before: the call inside the lambda put subscribe_late in the setup scope,
    # whose creations were neither walked nor reported.
    info = _parse(_write(tmp_path, "helper.cpp", _HELPER_FROM_LAMBDA), tmp_path)
    assert [(e["kind"], e["topic"], e["method"]) for e in info.unbound_endpoints] == [
        ("subscription", "late_in", "subscribe_late")]


_BASE_HPP = """#ifndef PROBE907__BASE_HPP_
#define PROBE907__BASE_HPP_
#include <memory>
#include <string>
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int32.hpp"
namespace probe907 {
using Int32 = std_msgs::msg::Int32;
class HeaderBase : public rclcpp::Node {
public:
  explicit HeaderBase(const std::string & name) : Node(name) {
    pub_ = create_publisher<Int32>("hb_out", 10);
    sub_ = create_subscription<Int32>("hb_in", 10,
      std::bind(&HeaderBase::on_in, this, std::placeholders::_1));
  }
protected:
  virtual int transform(int x) = 0;
private:
  void on_in(Int32::ConstSharedPtr m) { Int32 o; o.data = transform(m->data); pub_->publish(o); }
  rclcpp::Publisher<Int32>::SharedPtr pub_;
  rclcpp::Subscription<Int32>::SharedPtr sub_;
};
}  // namespace probe907
#endif
"""

_HEADER_NODE = """#include <memory>
#include "probe907/base.hpp"
class Derived : public probe907::HeaderBase {
public:
  Derived() : HeaderBase("header_base") {}
protected:
  int transform(int x) override { return x * 2; }
};
int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Derived>());
}
"""


def _header_package(tmp_path: Path, header: str) -> Path:
    pkg = tmp_path / "src" / "probe907"
    (pkg / "include" / "probe907").mkdir(parents=True)
    (pkg / "src").mkdir()
    (pkg / "package.xml").write_text("<package><name>probe907</name></package>")
    (pkg / "include" / "probe907" / "base.hpp").write_text(header)
    cpp = pkg / "src" / "header_base.cpp"
    cpp.write_text(_HEADER_NODE)
    return cpp


@requires_ros_headers("base class in a header")
def test_endpoints_of_header_base_are_extracted(tmp_path: Path):
    # Before: 1 nodes, 0 topics: the base constructor's body in the header was
    # skipped by the preamble parse, so the node had no endpoints at all.
    info = _parse(_header_package(tmp_path, _BASE_HPP), tmp_path)
    assert info.base_classes_merged == ["HeaderBase"]
    assert [p.topic for p in info.publishers] == ["hb_out"]
    assert [(s.topic, s.callback) for s in info.subscribers] == [("hb_in", "on_in")]
    # Before: publishers_used [] (the publisher's member name was read from the .cpp).
    [cb] = [c for c in info.callbacks if c.name == "on_in"]
    assert cb.publishers_used == ["hb_out"]


@requires_ros_headers("base constructor defined elsewhere")
def test_base_constructor_defined_in_another_unit_is_refused(tmp_path: Path):
    # Before: analyzed as a node with no endpoints.
    from colcon_lf.node_analysis.clang_parser import NodeSourceError

    declared_only = _BASE_HPP.replace(
        """  explicit HeaderBase(const std::string & name) : Node(name) {
    pub_ = create_publisher<Int32>("hb_out", 10);
    sub_ = create_subscription<Int32>("hb_in", 10,
      std::bind(&HeaderBase::on_in, this, std::placeholders::_1));
  }""",
        "  explicit HeaderBase(const std::string & name);")
    with pytest.raises(NodeSourceError) as err:
        _parse(_header_package(tmp_path, declared_only), tmp_path)
    assert "derives from probe907::HeaderBase, whose constructor is not defined" in str(err.value)


def test_cmake_compile_options_define_selects_variant(tmp_path: Path):
    # Before: target_definitions {} for variant_b, so without compile_commands.json
    # the #ifdef USE_B variant was analyzed as the default one (variant_a_out).
    from colcon_lf.node_analysis.cmake_parser import parse

    cml = tmp_path / "CMakeLists.txt"
    cml.write_text(
        "project(probe907)\n"
        "add_definitions(-DGLOBAL_A)\n"
        "add_compile_definitions(GLOBAL_B=2)\n"
        "add_executable(variant_a src/variant.cpp)\n"
        "add_executable(variant_b src/variant.cpp)\n"
        "target_compile_options(variant_b PRIVATE -Wall -DUSE_B -D LEVEL=3)\n"
    )
    info = parse(cml)
    assert info.target_definitions["variant_b"] == [
        "-DGLOBAL_B=2", "-DGLOBAL_A", "-DUSE_B", "-DLEVEL=3"]
    assert info.target_definitions["variant_a"] == ["-DGLOBAL_B=2", "-DGLOBAL_A"]


def test_leftover_substitution_is_listed():
    # Before: only a WARNING line; analysis wrote the system with namespace
    # '/$(var robot)' and exited 0.
    from colcon_lf.verb.analyze import leftover_substitutions

    def node(**kw):
        base = dict(name="va", executable="variant_a", namespace=None, remappings=[],
                    parameters={}, condition_result=None)
        base.update(kw)
        return SimpleNamespace(**base)

    graph = SimpleNamespace(all_nodes=[
        node(namespace="/$(var robot)"),
        node(name="ok", namespace="/r1", remappings=[("in", "/r1/in")],
             parameters={"frame": "base", "list": ["a", "b"]}),
        node(name="p", parameters={"topics": ["x", "$(env T)"]}),
        node(name="off", namespace="$(var x)", condition_result=False),
    ])
    assert leftover_substitutions(graph) == [
        "node 'va' namespace '/$(var robot)'",
        "node 'p' parameter 'topics' '$(env T)'",
    ]


def test_analyze_exit_code_names_error_hazards(tmp_path, monkeypatch, capsys):
    # Before: '==> All 1 launch file(s) analyzed successfully' and exit 0 after
    # '[ERROR] RCLLF-H012'.
    pytest.importorskip("colcon_core.verb", reason="colcon_core not available")
    from colcon_lf.verb import analyze

    monkeypatch.setattr(analyze, "_analyze_one", lambda **kw: analyze.HAZARD_EXIT)
    monkeypatch.setattr(analyze, "_discover_targets",
                        lambda *a, **k: [("probe907", "lambda_srv.launch.py", tmp_path)])
    monkeypatch.setattr(analyze, "_refuse_output_collisions", lambda targets: None)
    monkeypatch.setattr(analyze, "_refuse_generated_name_collisions", lambda *a: None)
    (tmp_path / "src").mkdir()
    args = SimpleNamespace(
        package="probe907", workspace=str(tmp_path), launch_file=None, format="json",
        output_dir=None, viz_only=False, launch_only=False, launch_arg=[])
    assert analyze.AnalyzeVerb().main(context=SimpleNamespace(args=args)) == 3
    assert "1 with error hazards that generation refuses" in capsys.readouterr().err
