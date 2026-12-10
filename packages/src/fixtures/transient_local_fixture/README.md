# transient_local_fixture

`tl_pub` publishes 42 once, in its constructor, on the `transient_local` topic
`tl_latched`, and 1, 2, ... every 100 ms on the volatile `tl_live`. `tl_sub` logs
every sample of both (`TL got latched 42`, `TL got live 1`, ...).

- `tl_latch`: `tl_latched` is `KeepLast(1)`. Under stock ROS 2 the subscriber gets 42
  once, before the first live sample; under rcllf the binding replays it at the start tag.
- `tl_latch_deep`: `tl_latched` is `KeepLast(2)`. `colcon lf-analyze` reports
  `RCLLF-H018` and generation refuses the system.
