#!/usr/bin/env python3
# Copyright 2026 rcllf Contributors
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""
Verdict table of one maxwait chain run.

Reads the launch log of a generated maxwait_chain_fixture system (one process
or federated), and prints per edge the outcome counts, every dispatch that was
not MATCHED, and the dispatches around the stalled tick, with the binding's
cutoff and the logical tag of each dispatch. Usage:

    chain_verdicts.py LOG [--stall-tick N] [--span K]

--stall-tick N (default: the tick of the "chain_s: stall" line, if any) and
--span K (default 3) select the ordinals N-K .. N+K shown in full.
"""
import argparse
from collections import Counter, defaultdict
import json
import re
import sys


def events(log, kind):
    """
    Dispatch events keyed by (launch process prefix, edge id).

    A federated launch prefixes every line with [federate__<name>-N] and each
    federate numbers its edges locally, so the prefix is part of the key.
    """
    out = []
    for prefix, m in re.findall(r'^(?:\[([^\]]*)\] )?.*?(\{"event":"corr".*?\})\s*$', log, re.M):
        try:
            ev = json.loads(m)
        except json.JSONDecodeError:
            continue
        if ev.get('kind') == kind:
            ev['key'] = f"{prefix}:{ev['edge']}"
            out.append(ev)
    return out


def edges(log):
    """(launch process prefix, edge id) -> (subscriber key, topic), from the admitted lines."""
    return {f'{prefix}:{e}': (sub, topic) for prefix, e, sub, topic in re.findall(
        r'^(?:\[([^\]]*)\] )?.*rcllf corr: admitted (?:ingress )?edge (\d+) \S+ -> (\S+)'
        r" on '([^']+)'", log, re.M)}


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('log')
    ap.add_argument('--stall-tick', type=int, default=None)
    ap.add_argument('--span', type=int, default=3)
    args = ap.parse_args()
    with open(args.log, encoding='utf-8', errors='replace') as fh:
        log = fh.read()

    stall = args.stall_tick
    m = re.search(r'chain_s: stall tick=(\d+) ms=(\d+)', log)
    if stall is None and m:
        stall = int(m.group(1))
    print(f"stall line: {m.group(0) if m else 'none'}; stall tick used: {stall}")

    names = edges(log)
    for e, (sub, topic) in sorted(names.items()):
        print(f'edge {e}: {sub} <- {topic}')

    disp = events(log, 'dispatch')
    by_edge = defaultdict(list)
    for ev in disp:
        by_edge[ev['key']].append(ev)
    for e in sorted(by_edge):
        evs = by_edge[e]
        counts = Counter(ev['outcome'] for ev in evs)
        sub, topic = names.get(e, ('?', '?'))
        print(f'\n== edge {e} ({sub} <- {topic}): {len(evs)} dispatches '
              + ', '.join(f'{k}={v}' for k, v in sorted(counts.items())))
        print('   ordinal outcome      elapsed_ms  cutoff_ms  wait_ms'
              '  (cutoff_ms counts from the run start)')
        shown = set()
        for ev in evs:
            o = ev['ordinal']
            near = stall is not None and abs(o - stall) <= args.span
            if ev['outcome'] != 'MATCHED' or near:
                shown.add(o)
                cut = ev.get('cutoff_elapsed', -1)
                print(f"   {o:7d} {ev['outcome']:12s} {ev['elapsed'] / 1e6:10.1f} "
                      f"{(cut / 1e6) if cut >= 0 else float('nan'):10.1f} "
                      f"{ev.get('wait_us', 0) / 1e3:8.1f}")
        if not shown:
            print('   (all MATCHED, nothing near the stall tick)')

    rec = re.findall(
        r'^(?:\[([^\]]*)\] )?.*rcllf corr: (\{"event":"reconcile".*\})\s*$', log, re.M)
    print()
    for prefix, js in rec or [('', 'MISSING')]:
        print(f'reconcile [{prefix}]: {js}')
    got = re.findall(r'chain_a: got payload=s(\d+)', log)
    got_b = re.findall(r'chain_b: got payload=a(\d+):s(\d+)', log)
    print(f'chain_a received {len(got)} s-samples; chain_b received {len(got_b)} a-samples')
    if stall is not None:
        win = [int(x) for x in got if abs(int(x) - stall) <= args.span]
        print(f'chain_a s-ticks near the stall: {win}')
        winb = [(int(a), int(s)) for a, s in got_b if abs(int(s) - stall) <= args.span]
        print(f'chain_b (a-tick, s-tick) near the stall: {winb}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
