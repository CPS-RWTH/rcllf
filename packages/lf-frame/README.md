# packages/lf-frame/: the runtime packages

Generated programs link these packages. An application package in `packages/src/`
depends on one of them only when it uses an rcllf variant of a ROS 2 library or the plant
interface.

| Package | Contents |
|---|---|
| `rcllf_binding` | The binding between the Lingua Franca runtime and `rclcpp`: it registers nodes, runs their callbacks from reactions, and tags, holds and reconciles messages. Public header: `rcllf_binding.h`. |
| `rcllf_msgs` | The message types the binding uses on the wire. |
| `rcllf_message_filters` | rcllf variants of the `message_filters` synchronizers (experimental). |
| `rcllf_tf2` | An rcllf variant of the `tf2` buffer lookup (experimental). |
| `rcllf_plant` | The interface to a simulated plant. MuJoCo is the only plant that ships. |

`rcllf_binding` depends on `rcllf_msgs` and on the Lingua Franca C runtime in
`third_party/reactor-c`.

[rcllf_binding](../../docs/internals/binding.md) describes the binding's interface.
