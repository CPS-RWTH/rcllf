# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
"""``PublisherInfo.published_in_constructor`` from the clang analysis.

Set for a publish the constructor makes itself or through a member helper it
calls, not for one in a timer callback or in a lambda the constructor only
creates. The generator replays such a sample on a transient_local KeepLast(1)
publisher at the start tag (``tests/generation/test_transient_local_replay.py``).

To falsify: drop the ``_mark_constructor_publishes`` call in ``parse_node``
and ``test_constructor_and_helper_publishes_are_marked`` fails with
``{'direct': False, 'helper': False, ...}``.
"""

from __future__ import annotations

from pathlib import Path

import pytest

pytest.importorskip("clang.cindex", reason="libclang not available")

from .ros_env import requires_ros_headers  # noqa: E402
from .test_r5fix_c_clang import _parse  # noqa: E402

_NODE = """
class Latch : public rclcpp::Node {
public:
  Latch() : Node("latch") {
    direct_ = create_publisher<Int32>("direct", rclcpp::QoS(1).transient_local());
    helper_ = create_publisher<Int32>("helper", rclcpp::QoS(1).transient_local());
    timer_pub_ = create_publisher<Int32>("timer", 10);
    lambda_pub_ = create_publisher<Int32>("lambda", 10);
    Int32 m;
    m.data = 42;
    direct_->publish(m);
    announce();
    t_ = create_wall_timer(std::chrono::milliseconds(100), std::bind(&Latch::tick, this));
    l_ = create_wall_timer(std::chrono::milliseconds(100), [this]() {
      Int32 x; lambda_pub_->publish(x); });
  }
private:
  void announce() { Int32 m; helper_->publish(m); }
  void tick() { Int32 m; timer_pub_->publish(m); }
  rclcpp::Publisher<Int32>::SharedPtr direct_, helper_, timer_pub_, lambda_pub_;
  rclcpp::TimerBase::SharedPtr t_, l_;
};
int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Latch>());
}
"""


@requires_ros_headers("constructor publish")
def test_constructor_and_helper_publishes_are_marked(tmp_path: Path):
    info = _parse(tmp_path, "latch.cpp", _NODE)
    marked = {p.topic: p.published_in_constructor for p in info.publishers}
    assert marked == {"direct": True, "helper": True, "timer": False, "lambda": False}, marked
    direct = next(p for p in info.publishers if p.topic == "direct")
    assert (direct.qos_durability, direct.qos_history, direct.qos_depth) == (
        "transient_local", "keep_last", 1), direct
