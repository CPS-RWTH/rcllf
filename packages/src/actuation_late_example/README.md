# actuation_late_example

A 10 Hz actuator command with an output deadline. A publish that leaves more than
`output_deadline_ns` after the tag of its reaction is reported as `actuation_late` and
published anyway
([`publishers.<node>.<topic>.output_deadline_ns`](../../../docs/reference/execution-yaml.md#publishers-output-deadline)).

| Node | What it does |
|---|---|
| `actuation_node` | a 100 ms timer; tick k publishes `1000 + 7 k` on `/actuation`. On ticks 3 and 7 the callback first busy-waits 30 ms |
| `sink_node` | subscribes to `/actuation` and logs each value. It runs under the node name `rcllf_binding`, the logger name of the binding |
| `rosout_watch_node` | subscribes to `/rosout` and logs each line it sees, to show that the deadline reports never reach `/rosout` |

The three launch files start the same nodes and differ only in `lf/<stem>.execution.yaml`:

| Launch | `output_deadline_ns` on `/actuation` | Late ticks |
|---|---|---|
| `bound` | 20 ms | 3 and 7, each at least 30 ms late |
| `off` | no entry, no check | none |
| `tiny` | 0 | every tick |

In all three the published values, the values the sink receives and the reactions that
run are the same: a late publish changes the log and the trace, not the output.

## Run

Inside the dev container, from `packages/`:

```bash
colcon lf --package actuation_late_example --timeout "2 sec"
source install/setup.bash
ros2 lf launch actuation_late_example bound
```

The timer's first tick runs one period after the start, so the run publishes ticks 0 to
19 at tags 100 ms to 2 s. Ticks 3 and 7 (tags 400 ms and 800 ms) each give a line such as

```text
rcllf actuation_late: RID 0 topic '/actuation' tag (400000000, 0) published 30268690 ns after its tag, above output_deadline_ns=20000000; published anyway
```

and at the end one summary line:

```text
rcllf output deadline summary: RID 0 topic '/actuation' output_deadline_ns=20000000 checked=20 late=2 max_lateness_ns=30278952
```

`test/test_actuation_late_system.py` runs the three systems and compares the late
ticks, the values and the reactions with values derived by hand from the node source and
the three files. `test/test_plant_record_actuation.py` checks the `RCLLF_PLANT_RECORD`
entries of the `bound` system. Both skip unless the generated systems are installed;
`ACTUATION_LATE_NO_SKIP=1` makes them fail instead.
