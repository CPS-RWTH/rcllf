# Copyright 2026 rcllf Contributors
# SPDX-License-Identifier: Apache-2.0
"""The NP scheduler wakes the worker that went idle last.

reactor-c's NP scheduler (``core/threaded/scheduler_NP.c``) put idle workers
to sleep on one counting semaphore and woke all of them with a broadcast, so
any of them could run the next level. With one worker per core the reactions
of a tag spread over every core; each core stayed mostly idle, a
utilization-driven frequency governor kept it at a low clock, and the
Autoware reference system fell behind physical time with the default
worker count. The fix is the local patch
``third_party/patches/reactor-c/0011-*.patch``: idle workers wait on a stack
and a release wakes the top. This test applies the patches to a copy of the
lfc install, the way ``docker/Dockerfile`` does, builds a program with 8
workers whose every tag has 4 levels of 2 reactions, and counts the threads
that ran a reaction from 100 to 300 ms, after the start of the workers and
before the shutdown tag. Two reactions run at once at most, so the two
workers that went idle last are enough; the test allows 3. The broadcast
wake used all 8.
"""

from __future__ import annotations

import re
import subprocess

WORKERS = 8

PROGRAM = """\
target C { workers: %d, timeout: 400 msec, logging: warn }

reactor Stage {
  preamble {=
    #include <pthread.h>
    extern unsigned int _lf_number_of_workers;
    static pthread_mutex_t stage_mu = PTHREAD_MUTEX_INITIALIZER;
    static pthread_t stage_threads[64];
    static int stage_count = 0;
    static void stage_note(void) {
      pthread_t me = pthread_self();
      pthread_mutex_lock(&stage_mu);
      int seen = 0;
      for (int i = 0; i < stage_count; i++) {
        if (pthread_equal(stage_threads[i], me)) { seen = 1; break; }
      }
      if (!seen && stage_count < 64) stage_threads[stage_count++] = me;
      pthread_mutex_unlock(&stage_mu);
    }
  =}
  input in: int
  output out: int
  timer t(0, 2 msec)
  reaction(t, in) -> out {=
    // Count from 100 to 300 ms. Workers start one after another, so the
    // first tags may run on any of them, and the last tag also runs the
    // shutdown reactions, four at one level.
    interval_t elapsed = lf_time_logical_elapsed();
    if (elapsed >= MSEC(100) && elapsed < MSEC(300)) stage_note();
    // 200 us of work, so the woken worker takes the level's second reaction.
    instant_t until = lf_time_physical() + USEC(200);
    while (lf_time_physical() < until) {}
    lf_set(out, 1);
  =}
  reaction(shutdown) {=
    pthread_mutex_lock(&stage_mu);
    printf("THREADS %%d WORKERS %%u\\n", stage_count, _lf_number_of_workers);
    pthread_mutex_unlock(&stage_mu);
  =}
}

main reactor {
  a0 = new Stage()
  a1 = new Stage()
  a2 = new Stage()
  a3 = new Stage()
  b0 = new Stage()
  b1 = new Stage()
  b2 = new Stage()
  b3 = new Stage()
  a0.out -> a1.in
  a1.out -> a2.in
  a2.out -> a3.in
  b0.out -> b1.in
  b1.out -> b2.in
  b2.out -> b3.in
}
""" % WORKERS


def test_reactions_stay_on_the_most_recently_idle_workers(patched_lfc, tmp_path):
    src = tmp_path / "src" / "WakeOrder.lf"
    src.parent.mkdir()
    src.write_text(PROGRAM)
    build = subprocess.run([str(patched_lfc), str(src)], capture_output=True, text=True,
                           timeout=600)
    assert build.returncode == 0, build.stdout + build.stderr
    run = subprocess.run([str(tmp_path / "bin" / "WakeOrder")], capture_output=True,
                         text=True, timeout=120)
    assert run.returncode == 0, run.stdout + run.stderr
    found = re.findall(r"^THREADS (\d+) WORKERS (\d+)$", run.stdout, flags=re.M)
    assert found, run.stdout + run.stderr
    threads = max(int(t) for t, _ in found)
    assert {int(w) for _, w in found} == {WORKERS}, found
    assert threads <= 3, (
        f"reactions ran on {threads} of {WORKERS} worker threads, at most 2 at once: "
        f"the scheduler woke a worker other than the most recently idle one\n{run.stdout}"
    )
