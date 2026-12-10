# template_base_fixture

`tb_feed` publishes 1, 2, ... every 100 ms on `tb_in`. `tb_echo` is
`class Echo : public EchoBase<std_msgs::msg::Int32>`; every endpoint lives in the
template base (`include/template_base_fixture/echo_base.hpp`): a subscription on
`tb_in` that publishes `value * 10` on `tb_out` (the derived class's `convert`),
and a 250 ms timer that publishes 1, 2, ... on `tb_beat`. `tb_sink` logs both
(`TB sink out 10`, `TB sink beat 1`, ...).

- `tb_inherit`: feed, echo and sink. `colcon lf-analyze` reads the template base with
  its argument substituted (`std_msgs::msg::Int32`), so the system generates and runs.
- `tb_scaled`: `class Scaled : public ScaledBase<std_msgs::msg::Int32, 3>`. `kScale` is
  a value template parameter: `colcon lf-analyze` reports `RCLLF-H015` and generation
  refuses the system.
