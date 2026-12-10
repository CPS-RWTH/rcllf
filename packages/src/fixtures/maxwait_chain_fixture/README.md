# maxwait_chain_fixture

A three-hop timer chain for the cutoff of a wait
([Counting the cutoff from the tag](../../../../docs/guarantees/delivery.md#counting-the-cutoff-from-the-tag)).
The system is small enough to predict each cutoff by hand.

```text
chain_s --/chain/s--> chain_a --/chain/a--> chain_b
```

Every node runs a 10 ms wall timer. `chain_s` publishes one sample per tick.
`chain_a` keeps the latest `/chain/s` payload and its own timer publishes it
on `/chain/a`. `chain_b` keeps the latest `/chain/a` payload and logs it.

## Constants

| Constant | Value | Why |
|---|---|---|
| timer period | 10 ms | fast enough that a 60 ms stall spans several periods |
| maxwait T (both edges) | 50 ms | five periods; the stall exceeds it by one period |
| stall | 60 ms | T plus one period: the stalled publication is late by 10 ms, the next one by less than 1 ms |
| stall tick | 100 | 1 s into the run, after the start and before the publisher stops |
| ticks | 300 | 3 s of publishing, so a run counts a fixed number of samples |
| T_B cumulative | 100 ms | `T_A + T_B` per hop: a `/chain/a` sample held by `chain_a`'s join for up to `T_A` still meets its cutoff at `chain_b` |

## Environment variables (read once at start)

| Variable | Default | Meaning |
|---|---|---|
| `CHAIN_S_STALL_TICK` | -1 (off) | tick whose timer callback sleeps before publishing, once |
| `CHAIN_S_STALL_MS` | 60 | length of that sleep in milliseconds |
| `CHAIN_S_TICKS` | 300 | number of ticks that publish |

## Expected cutoffs

A wait has a cutoff only between processes; in one process every dispatch is
MATCHED. The figures below hold for the per-node federation.

The cutoff of a sample published at tag `t` is `t + max(0, d) + T + eps`, with the
logical delay `d = 0` here. Tick `n` runs at tag `t_n`, `(n + 1) * 10` ms after the
start (the first tick comes one period after the start). With `n = 100` the stall
covers `t_n` to `t_n + 60`.

| Sample | Cutoff | Outcome |
|---|---|---|
| `s_n` at chain_a | `t_n + 50` | late: published 60 ms after `t_n` |
| `s_{n+1}` at chain_a | `t_{n+1} + 50 = t_n + 60` | late: its activation starts after the stall, just after the cutoff |
| `a_n` at chain_b | `t_n + 50` | late with `T_B = 50`: chain_a waits for `s_n` up to `t_n + 50` and publishes after that; on time with `T_B = 100` |
| `a_{n+1}` at chain_b | `t_n + 60` | late with `T_B = 50` for the same reason with `s_{n+1}`; on time with `T_B = 100` |
| every other sample | tag + 50 | MATCHED |

A late sample at chain_a delays chain_a's own publication of that tag to the
cutoff, and the cutoff at chain_b counts from the same tag. The wait at the first
hop is charged to the budget of the second, so per-hop timeouts have to be
cumulative.

With a 60 ms stall the lateness of `s_{n+1}` is under 1 ms. Use
`CHAIN_S_STALL_MS=65` or more where the verdict must not depend on dispatch cost.

The configs in `config/`:

| File | Setting |
|---|---|
| `chain.execution.yaml` | T 50 ms on both edges |
| `chain_cumulative.execution.yaml` | T_A 50 ms, T_B 100 ms |
| `chain_tag_delay.execution.yaml` | T 50 ms on both edges, `d` = 30 ms on `/chain/a` through `connections.after_delay` |

## Run it

Inside the dev container, from `packages/`, as a per-node federation:

```bash
colcon lf-analyze --package maxwait_chain_fixture
colcon lf-generate --system-json lf-analysis/maxwait_chain_fixture/chain/system.json \
  --federate per-node \
  --exec-config src/fixtures/maxwait_chain_fixture/config/chain.execution.yaml
colcon build --packages-select lf_generated_maxwait_chain_fixture_chain_federated \
  lf_generated_maxwait_chain_fixture_chain_federated_chain_s \
  lf_generated_maxwait_chain_fixture_chain_federated_chain_a \
  lf_generated_maxwait_chain_fixture_chain_federated_chain_b
source install/setup.bash
CHAIN_S_STALL_TICK=100 RCLLF_TRACE_CALLBACKS=1 timeout -s INT 8 \
  ros2 launch lf_generated_maxwait_chain_fixture_chain_federated \
  lf_chain_federated.launch.py > run.log 2>&1
python3 -I src/fixtures/maxwait_chain_fixture/scripts/chain_verdicts.py run.log
```

`chain_verdicts.py` prints per edge the outcome counts and the dispatches around the
stalled tick. A dispatch's ordinal `k` is the one at `k * 10` ms after the start, so
ordinals 101 and 102 are ticks 100 and 101; `elapsed_ms` is its tag and `cutoff_ms` the
cutoff, both counted from the start. With `chain.execution.yaml`:

```text
== edge federate__chain_a-3:1 (ChainA <- /chain/s): 300 dispatches MATCHED=298, NOT_READY=2
   ordinal outcome      elapsed_ms  cutoff_ms  wait_ms  (cutoff_ms counts from the run start)
       100 MATCHED          1000.0     1050.0      0.1
       101 NOT_READY        1010.0     1060.0      0.1
       102 NOT_READY        1020.0     1070.0      0.0
       103 MATCHED          1030.0     1080.0      0.1

== edge federate__chain_b-4:0 (ChainB <- /chain/a): 666 dispatches MATCHED=664, NOT_READY=2
       101 NOT_READY        1010.0     1060.0      0.1
       102 NOT_READY        1020.0     1070.0      0.0
```

With `chain_cumulative.execution.yaml` the `/chain/a` edge has no NOT_READY dispatch
(`MATCHED=665`, cutoffs 100 ms after the tag). The number of `/chain/a` dispatches
depends on how long the launch ran before the SIGINT.

