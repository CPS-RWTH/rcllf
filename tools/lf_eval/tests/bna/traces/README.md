# Recorded bna_example traces

The `RCLLF_BNA` lines of two one-process runs of `packages/src/bna_example`
(2026-12-03, dev image, binding built with `-DRCLLF_CORR_TEST_HOOKS=ON`):

```bash
docker/lf_build.sh bna_example
ros2 lf launch bna_example bringup 2>&1 | grep -o 'RCLLF_BNA .*' > single.log
RCLLF_TEST_CORR_DROP_SAMPLE=<candidate edge>:10 ROS2_LF_TAKE_TIMEOUT_MS=100 \
  ros2 lf launch bna_example bringup 2>&1 | grep -o 'RCLLF_BNA .*' > single_drop.log
```

`<candidate edge>` is the number in the run's
`rcllf corr: admitted edge <n> ... on '/bna/candidate'` line. Each run is stopped
once both lone candidates have expired.
