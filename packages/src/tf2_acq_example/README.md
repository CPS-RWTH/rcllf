# tf2_acq_example

Showcase of tf2 acquisition-time lookups under rcllf (see
[Use Synchronizers and tf2](../../../docs/guides/synchronizers-and-tf2.md#tf2-lookups)).

- `tf_source_node` broadcasts `world -> sensor_link` on `/tf` every 20 ms with
  `x = t` (1 m/s, t in seconds since its first tick) for ticks 0 to 15, a
  `world -> held_link` (y = 1 m) only at ticks 0 and 10, and one static
  `world -> static_link` (y = 2 m) on `/tf_static` at tick 0.
- `acq_sampler_node` owns a `tf2_ros::Buffer`, a `TransformListener` and an
  `rcllf_tf2::AcquisitionLookup` (wait bound 55 ms, `on_timeout` reject), and
  asks for the transforms of cases T1 to T7 from a 30 ms timer.

Under rcllf each timer fires first one period after the start tag, as in
rclcpp: the broadcaster at 20 ms, the sampler at 30 ms. The sampler's first tick
is t0. The listener's `/tf` and `/tf_static` reach the Buffer in LF reactions one
microstep after the broadcaster's tag, and every outcome is a function of the tag.

```bash
colcon lf --package tf2_acq_example
ros2 launch lf_generated_tf2_acq_example_bringup lf_bringup.launch.py
```

## Expected values (derived by hand before the first converted run)

Times are ms after t0, the sampler's first tick. The broadcaster's first tick
is 10 ms earlier, so `/tf` samples of sensor_link exist at -10, 10, ..., 290 with
x = (stamp + 10 ms) in seconds; tf2 interpolates linearly between the two samples
around a stamp, and accepts a stamp equal to a sample. Re-derived for the first
tick one period after start; before, both timers started at t0.

| Case | Request tag | Stamp | Derivation | Outcome |
|---|---|---|---|---|
| T1 | 60 | 30 | stamp equals the sample of 30 (arrived at 30 + 1 microstep), x = 0.04 | ok at 60, x = 0.040 |
| T2 | 90 | 80 | newest sample 70 < 80; the 90 sample arrives at the request's tag, next microstep; 0.08 + 0.02 x 10/20 | ok at 90, x = 0.090, logical wait 0 |
| T5 | 90 | 90 | held_link has only stamp -10; its next sample (190) is after the deadline 90 + 55 = 145 | reject at 145 |
| T3 | 120 | 125 | newest sample 110 < 125; the 130 sample arrives at 130 + 1 microstep; 0.12 + 0.02 x 15/20 | ok at 130, x = 0.135, logical wait 10 |
| T6 | 150 | 150 | static_link is static, valid at every stamp | ok at 150, (0, 2) |
| T7 | 180 | 170 | ghost_link is never published; at the deadline 235 tf2 reports an unknown frame, not an extrapolation | failure at 235 |
| T4 | 330 | 320 | the last sensor sample is 290 (tick 15); nothing newer arrives by 385 | reject at 385 |

`corpus/t1_t7_expected.tsv` holds this table; `corpus/t1_t7_events.tsv` is the
same schedule in LF delivery order, which the O1 oracle
(`test/test_o1_oracle.cpp`, a plain `tf2::BufferCore` replay without the
adapter) turns into the same table. The converted run is checked against it by
`tools/colcon_lf/tests/runtime/test_runtime_tf2_acq.py` (20 runs, byte-identical
outcome streams) with the reader in `tools/lf_eval/lf_eval/tf2_acq/`.

## Constants

| Constant | Value | Provenance |
|---|---|---|
| `/tf` period | 20 ms | showcase choice: T3 waits for the next sample (10 ms since timers fire first one period after start) |
| wait bound | 55 ms | showcase choice: deadlines at 30k + 55 ms never coincide with a `/tf` tag (20k - 10 after t0) or a request tag (multiples of 30) |
| velocity | 1 m/s along x | showcase choice: x equals the stamp in seconds |
| sample period | 30 ms | showcase choice: not a multiple of 20 ms, so stamps fall between and on `/tf` samples |
