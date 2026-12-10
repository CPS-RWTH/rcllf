# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0

"""Correspondence sizing of the LF generator.

Concern: the rates, burst and reader-depth bounds that size each admitted
correspondence edge, the local-only timeout warning and the width checks.
Split out of ``lf_generator``; ``lf_generator`` re-exports every
name.
"""

from __future__ import annotations

import warnings

from colcon_lf.comm_analysis.models import SystemCommunication
from colcon_lf.generation.lf_model import CorrEdge
from colcon_lf.exec_config.policies import period_ms_to_ns
from colcon_lf.exec_config.resolve import CorrBoundsConfig
from colcon_lf.generation.node_identity import NodeIdentity
from colcon_lf.node_analysis.models import NodeInfo
from colcon_lf.generation.lf_gen_common import (
    XFED_RECORD_CAP,
    _match_endpoint_infos,
    bna_input_callback,
)
from colcon_lf.generation.lf_gen_fan_in import _fan_in_note


class _Unsized(Exception):
    """An edge's publication count in a window has no finite bound."""

    def __init__(self, reason: str, detail: str):
        super().__init__(detail)
        self.reason = reason


# C++ field widths of CorrEdgeSpec (corr_table_api.h): the bounds are emitted as
# ``u`` literals into uint32_t, the times as ``LL`` literals into int64_t.
_UINT32_MAX = 2**32 - 1


_INT64_MAX = 2**63 - 1


def _sync_calls_per_input(node: NodeInfo, cb_name: str) -> tuple[int | None, str]:
    """``(n, why)``: synchronizer callbacks one dispatch of *cb_name* can run.

    1 for an ordinary callback. For a message_filters input callback
    ``<cb>_via_<member>`` it is the policy's bound on
    sync callbacks per ``Synchronizer::add()``, read in the deployed Jazzy
    message_filters 4.11.17 headers
    (/opt/ros/jazzy/include/message_filters/message_filters/sync_policies/):

    * ExactTime (exact_time.h:103-115, 151-173): ``add()`` stores the event
      in one timestamp tuple and calls ``checkTuple`` once, which signals at
      most that tuple: 1.
    * ApproximateTime (approximate_time.h:209-255, 505-527, 701): every
      ``publishCandidate`` signal pops one message from every input deque
      (``recoverAndDelete``), and the input not being added holds at most Q
      messages (deque plus past, kept at Q by ``add``'s overflow branch,
      :232) and gains none during the serialized call, so one ``add()``
      signals at most Q times, Q the resolved queue size.

    BoundedNearestToAnchor and an unresolved Q give None (no proven bound).
    """
    sub = next((s for s in node.subscribers if s.callback == cb_name), None)
    if sub is None or not sub.sync_callback:
        return 1, ""
    mf = node.message_filters
    sync = next((s for s in (mf.synchronizers if mf else []) if s.callback == sub.sync_callback),
                None)
    if sync is None:
        return None, f"synchronizer of {sub.sync_callback} not found"
    if sync.policy == "ExactTime":
        return 1, "ExactTime 1 sync callback per add()"
    if sync.policy == "ApproximateTime":
        if sync.queue_size is None or sync.queue_size <= 0:
            return None, (f"ApproximateTime queue size of {sync.member_variable} is not resolved "
                          f"(parameter {sync.queue_param!r})")
        return sync.queue_size, f"ApproximateTime Q={sync.queue_size} sync callbacks per add()"
    return None, f"no proven sync callback bound for policy {sync.policy}"


def _reader_depth(bounds: CorrBoundsConfig, e: CorrEdge, burst: int | None) -> int:
    """KEEP_LAST depth of *e*'s reader.

    A declared ``reader_depth`` is kept as written, so a burst above it still
    refuses the edge (``reader_depth_below_burst``). Undeclared, it is the
    registry default (8) raised to the edge group's proven one-invocation
    burst: the reader must hold one whole invocation, or
    the invocation overwrites itself before ingress takes it, and the fusion
    edge's ApproximateTime burst is Q = 9 > 8. A larger depth costs only
    reader memory.
    """
    declared = bounds.reader_depth.get((e.sub_node, e.sub_topic))
    if declared is not None:
        return declared
    return max(bounds.depth(e.sub_node, e.sub_topic), burst or 0)


class _CorrRates:
    """``N_e(W)`` of W3 design 3.4: publications on edge *e* in any window of length W.

    Timer callback with period P: ``floor(W / P) + 1`` invocations. Subscription
    callback: the sum of ``N_i(W)`` over the admitted edges feeding it, or
    ``floor(W / min_input_period) + 1`` when exec-config declares that period.
    ``N_e(W) = k_e * sum of the invocations of e's publishing callbacks``.
    """

    def __init__(self, edges, nodes, communication, bounds, runtime_to_key, overrides, scopes=None):
        self.nodes = nodes
        self.scopes = scopes or {}
        self.bounds = bounds
        self.overrides = overrides
        # Twin subscriptions give one (topic, pub, sub) several
        # edges, told apart by their subscription callback.
        self.by_key: dict[tuple[str, str, str], list[CorrEdge]] = {}
        for e in edges:
            self.by_key.setdefault((e.topic, e.pub_node, e.sub_node), []).append(e)
        self.topics = list(communication.topics)
        self.runtime_to_key = runtime_to_key
        self.inputs: dict = {}  # bound_inputs of the edge being sized
        self.record = False  # fill self.inputs only on the pass that sizes retain

    def k(self, e: CorrEdge, cb_name: str) -> tuple[int, str]:
        """``(k, source)`` of one publishing callback of *e* (W3 slice S3).

        A declared ``max_publishes_per_invocation`` wins, otherwise the
        analyzer's count of publish call sites outside any loop proves it.
        """
        declared = self.bounds.burst.get(e.pub_node)
        if declared is not None:
            return declared, "declared"
        node = self.nodes[e.pub_node]
        cb = next((c for c in node.callbacks if c.name == cb_name), None)
        proven = cb.publish_bounds.get(e.pub_topic) if cb is not None else None
        if proven is None:
            why = (cb.publish_unbounded.get(e.pub_topic) if cb is not None else None) or "not analyzed"
            raise _Unsized(
                "burst_unbounded",
                f"{e.pub_node}.{cb_name} has no proven publish bound on {e.pub_topic} ({why}) "
                f"and no max_publishes_per_invocation is declared for node '{e.pub_node}'",
            )
        factor, why = _sync_calls_per_input(node, cb_name)
        if factor is None:
            raise _Unsized(
                "burst_unbounded",
                f"{e.pub_node}.{cb_name}: {why}, and no max_publishes_per_invocation is "
                f"declared for node '{e.pub_node}'",
            )
        return proven * factor, "proven" if factor == 1 else f"proven x {why}"

    def edge(self, e: CorrEdge, window_ns: int, stack: tuple = ()) -> int:
        total = 0
        for cb in e.pub_callbacks:
            k, _ = self.k(e, cb)
            total += k * self.callback(e.pub_node, cb, window_ns, stack)
        return total

    def callback(self, node_key: str, cb: str, window_ns: int, stack: tuple) -> int:
        if (node_key, cb) in stack:
            raise _Unsized("rate_unbounded", f"callback cycle through {node_key}.{cb}")
        stack = (*stack, (node_key, cb))
        node = self.nodes[node_key]
        total = 0
        triggers = 0
        periods = []
        for t in node.timers:
            if t.callback != cb:
                continue
            triggers += 1
            period_ns = period_ms_to_ns(self.overrides.get(node_key, {}).get(cb, t.period_ms))
            if period_ns is None:
                raise _Unsized(
                    "period_unknown",
                    f"timer of {node_key}.{cb} has no known period from 1 ns to the int64 "
                    "nanosecond range",
                )
            periods.append(period_ns)
            total += window_ns // period_ns + 1
        if periods and self.record:
            # One entry per timer: two timers on one callback both count.
            self.inputs.setdefault("periods_ns", {})[f"{node_key}.{cb}"] = periods
        for sub in node.subscribers:
            if sub.callback != cb:
                continue
            triggers += 1
            total += self.subscription(node_key, sub, window_ns, stack)
        if triggers == 0:
            raise _Unsized("rate_unbounded", f"{node_key}.{cb} has no timer or subscription")
        return total

    def subscription(self, node_key: str, sub, window_ns: int, stack: tuple) -> int:
        declared = self.bounds.min_input_period_ms.get((node_key, sub.topic))
        if declared is not None:
            period_ns = period_ms_to_ns(declared)
            if period_ns is None:
                raise ValueError(
                    f"min_input_period_ms={declared!r} of {node_key}:{sub.topic} is not a "
                    f"finite period from 1 ns to the int64 nanosecond range"
                )
            if self.record:
                self.inputs.setdefault("min_input_periods_ns", {})[f"{node_key}:{sub.topic}"] = period_ns
            return window_ns // period_ns + 1
        total = 0
        fed = False
        for tc in self.topics:
            subs = {self.runtime_to_key.get(s, s) for s in tc.subscribers}
            if node_key not in subs or not _match_endpoint_infos(
                tc.topic, [sub], self.scopes.get(node_key),
            ):
                continue
            for p in tc.publishers:
                pub_key = self.runtime_to_key.get(p, p)
                candidates = self.by_key.get((tc.topic, pub_key, node_key), [])
                upstream = next(
                    (e for e in candidates if e.sub_callback == sub.callback),
                    candidates[0] if candidates else None,
                )
                if upstream is None or upstream.edge_id is None:
                    raise _Unsized(
                        "rate_unbounded",
                        f"input {tc.topic} of {node_key} is fed from outside the "
                        f"admitted graph (publisher '{pub_key}'), and no "
                        f"min_input_period_ms is declared",
                    )
                try:
                    total += self.edge(upstream, window_ns, stack)
                except _Unsized as exc:
                    raise _Unsized(
                        "rate_unbounded", f"input edge {upstream.label()} is unbounded: {exc}",
                    ) from exc
                fed = True
        if not fed:
            raise _Unsized(
                "rate_unbounded",
                f"input {sub.topic} of {node_key} has no publisher in the system, and no "
                f"min_input_period_ms is declared",
            )
        return total


def _size_corr_edges(
    edges: list[CorrEdge],
    nodes: dict[str, NodeInfo],
    communication: SystemCommunication,
    *,
    bounds: CorrBoundsConfig,
    runtime_to_key: dict[str, str],
    timer_period_overrides: dict[str, dict[str, float]],
    scopes: dict[str, NodeIdentity] | None = None,
) -> None:
    """Refuse unsizable edges, renumber, and fill the bounds (W3 design 3.3 to 3.6).

    ``burst = k_e`` (the largest k of the edge's publishing callbacks, declared
    or proven by the analyzer), ``carrier = N_e(d_e + D_e)``, ``retain = N_e(d_e + D_e + L + eps) + 1``
    with D_e = T_e on a deferred edge (released at its cutoff) and 0
    otherwise, eps = 0 on a
    local edge and T_e on a cross-federate one (the binding refuses eps >= T_e). An
    edge whose burst bound, timer period or input rate is unknown is refused
    (``burst_unbounded``, ``period_unknown``, ``rate_unbounded``), which can
    make edges downstream of it unbounded in turn, so refusal runs to a fixed
    point before anything is sized. ``T_e`` is the subscription's own
    ``take_timeout_ms``: the binding counts it from the publication's commit
    (causal windows), so a publish delayed by an upstream join keeps its
    full ``d + T_e`` and nothing is chained over the publisher's inputs. ``L``
    is ``max_worker_lag_ms`` or twice the largest timeout of an admitted
    edge, and a declared ``L`` below that timeout is a configuration error.

    ``join: deferred`` marks an edge deferred. On a self edge it
    is a configuration error, since the sample is present at the drain and the
    opt-in would do nothing. On any admitted local edge it is a
    configuration error too. A local edge is decided when its publish returns
    (the publishing thread takes the sample, ``local_now``), so its join
    never waits and has no cutoff tag to defer to. T_e of such an edge only
    sizes L and so retention (a warning says so when it is declared), and
    under ``require_admitted`` a local ``sub_rebind`` edge, which cannot be
    decided at publish, is refused (``local_sub_rebind``).
    """
    for e in edges:
        e.deferred = bounds.deferred(e.sub_node, e.sub_topic)
        e.timeout_ns = bounds.timeout_ms(e.sub_node, e.sub_topic) * 1_000_000
        e.control_stop = bounds.control_failure_stop
        if e.deferred and e.pub_node == e.sub_node:
            raise ValueError(
                f"execution config: 'join: deferred' on {e.sub_node} '{e.sub_topic}' is not "
                f"supported, edge {e.label()} is a self edge whose sample is present at the "
                f"drain, so it never waits; remove the key")
        if e.deferred and e.role != "cross" and e.edge_id is not None:
            raise ValueError(
                f"execution config: 'join: deferred' on {e.sub_node} '{e.sub_topic}' is not "
                f"supported, local edge {e.label()} is decided at publish: its sample is taken "
                f"when the publish returns, so its join never waits and has no cutoff to "
                f"defer to; remove the key, it applies to cross-federate edges only")
    rates = _CorrRates(
        edges, nodes, communication, bounds, runtime_to_key, timer_period_overrides, scopes,
    )
    # A fan-in group is admitted as a unit, so a member refused
    # here takes the others along (``fan_in_member_refused``), and a group
    # rule refuses every member with its own reason.
    groups: dict[int, list[CorrEdge]] = {}
    for e in edges:
        if e.edge_id is not None and e.fan_in_group is not None:
            groups.setdefault(e.fan_in_group, []).append(e)

    def refuse(e: CorrEdge, reason: str) -> None:
        e.status, e.reason, e.edge_id = "legacy", reason, None
        group = groups.get(e.fan_in_group, [])
        rest = [m for m in group if m.edge_id is not None]
        if rest:
            note = _fan_in_note(group, f"member {e.label()} is legacy ({reason})")
        for m in rest:
            m.status, m.reason, m.edge_id, m.note = "legacy", "fan_in_member_refused", None, note

    def refuse_group(e: CorrEdge, reason: str, why: str) -> None:
        group = groups.get(e.fan_in_group) or [e]
        for m in group:
            m.status, m.reason, m.edge_id = "legacy", reason, None
            if len(group) > 1:
                m.note = _fan_in_note(group, why)

    def group_burst(e: CorrEdge) -> int | None:
        """Sum of the members' bursts, None while a member is unsized (it is
        refused on its own turn and takes the group along)."""
        try:
            return sum(max(rates.k(m, cb)[0] for cb in m.pub_callbacks)
                       for m in groups.get(e.fan_in_group) or [e])
        except _Unsized:
            return None

    if bounds.require_admitted:
        # A rebind reader's samples wait in DDS until the
        # binding admits it, so a local sub_rebind edge cannot be decided when
        # its publish returns and keeps a cutoff. The determinism claim of
        # require_admitted needs every local edge decided at publish.
        for e in edges:
            if e.edge_id is not None and e.sub_rebind and e.role != "cross":
                refuse(e, "local_sub_rebind")

    changed = True
    while changed:
        changed = False
        for e in edges:
            if e.edge_id is None:
                continue
            try:
                n = rates.edge(e, e.delay_ns)
                reason = None if n > 0 else "carrier_unsized"
            except _Unsized as exc:
                reason = exc.reason
            # One invocation's burst must fit the reader, or it
            # overwrites itself in DDS before ingress can take it.
            # The reader of a group keeps one history for all its writers, so
            # one invocation of every member must fit together.
            burst = group_burst(e) if reason is None else None
            depth = _reader_depth(bounds, e, burst)
            if burst is not None and burst > depth:
                refuse_group(e, "reader_depth_below_burst",
                             f"the members' bursts sum to {burst} > reader_depth {depth}")
                changed = True
                continue
            # D2: every record of one time crosses in one message
            # of at most XFED_RECORD_CAP, so the bound is over all coincident
            # timers of the edge, not one reaction's burst.
            if reason is None and e.role == "cross" and rates.edge(e, 0) > XFED_RECORD_CAP:
                reason = "xfed_record_cap"
            if reason is not None:
                refuse(e, reason)
                changed = True
        if not changed:
            # A deferred drain releases a record at its cutoff,
            # d + T_e after its publication, so a deferred group's members
            # must share one T_e (known limitation: release times are not equalized).
            for group in groups.values():
                live = [m for m in group if m.edge_id is not None]
                if len(live) > 1 and live[0].deferred and len({m.timeout_ns for m in live}) > 1:
                    timeouts = ", ".join(f"{m.pub_node} {m.timeout_ns} ns" for m in live)
                    refuse_group(live[0], "fan_in_release_mismatch",
                                 f"the deferred members' take timeouts differ ({timeouts})")
                    changed = True
    admitted = [e for e in edges if e.status == "admitted"]
    for new_id, e in enumerate(admitted):
        e.edge_id = new_id
    # The lead, the group's lowest edge id, names its drain, its
    # logical action and its wake.
    for group in groups.values():
        for m in group:
            if m.edge_id is not None:
                m.group_lead = min(x.edge_id for x in group if x.edge_id is not None)
    if not admitted:
        return
    _warn_local_only_timeouts(admitted, bounds)
    _warn_sync_queue_skew(admitted, nodes, rates)

    max_timeout_ns = max(e.timeout_ns for e in admitted)
    if bounds.max_worker_lag_ms is None:
        lag_ns = 2 * max_timeout_ns
    else:
        lag_ns = bounds.max_worker_lag_ms * 1_000_000
        if lag_ns < max_timeout_ns:
            raise ValueError(
                f"max_worker_lag_ms={bounds.max_worker_lag_ms} is below the largest "
                f"maxwait_ms of an admitted correspondence edge "
                f"({max_timeout_ns // 1_000_000}); "
                f"a drain may wait that long past its tag"
            )
    for e in admitted:
        e.max_lag_ns = lag_ns
        ks = {f"{e.pub_node}.{cb}": rates.k(e, cb) for cb in e.pub_callbacks}
        e.burst = max(k for k, _ in ks.values())
        e.reader_depth = _reader_depth(bounds, e, group_burst(e))
        # A deferred edge releases its record at the cutoff tag
        # t + d + T, not at t + d (correspondence.cpp release_micro_locked), so
        # its carrier holds every record of the last d + T and its drain runs
        # T later. Sized from d alone, a 25 ms brake edge (d = 5 ms, T =
        # 100 ms) got carrier 1 and lost 4 of 5 samples to push_overflow.
        defer_ns = max(0, e.timeout_ns) if e.deferred else 0
        e.carrier = rates.edge(e, e.delay_ns + defer_ns)
        # A retained sample lives from its arrival to its drain. The drain of
        # t + d (t + d + T when deferred) ends L later on the receiver's clock
        # (worker_lag_exceeded fails the run past L, checked after the join
        # wait too), and the arrival is no earlier than t - eps (the sender
        # commits at S(a) >= t on its own clock, at most eps apart). eps is 0
        # in one process and on one host. On a cross-federate edge the binding
        # refuses eps >= T at startup (xfed_bound_problem), so T stands in for
        # the runtime eps.
        eps_cover_ns = max(0, e.timeout_ns) if e.role == "cross" else 0
        window_ns = e.delay_ns + defer_ns + lag_ns + eps_cover_ns
        rates.inputs, rates.record = {}, True
        e.retain = rates.edge(e, window_ns) + 1
        rates.record = False
        e.bound_inputs = {
            "k": e.burst, "d_ns": e.delay_ns, "T_ns": e.timeout_ns, "L_ns": lag_ns,
            "W_ns": window_ns, **rates.inputs,
            "k_per_callback": {cb: {"k": k, "source": src} for cb, (k, src) in ks.items()},
        }
        if e.role == "cross":
            e.bound_inputs["records_per_time"] = rates.edge(e, 0)
            e.bound_inputs["eps_cover_ns"] = eps_cover_ns
        _check_corr_widths(e)


def local_now(e: CorrEdge) -> bool:
    """Whether an admitted edge is decided when its publish returns.

    A local edge (both ends in one process, ``role`` local, never a
    whole-system ``cross`` edge or an egress/ingress row) whose reader the
    binding holds from startup. A ``sub_rebind`` edge keeps its cutoff,
    and a deferred one cannot exist (generation error). The binding derives
    the same set (``Table::set_local_now``).
    """
    return (e.status == "admitted" and e.role == "local" and not e.sub_rebind
            and not e.deferred)


def _warn_local_only_timeouts(admitted: list[CorrEdge], bounds: CorrBoundsConfig) -> None:
    """Warn on a declared ``take_timeout_ms`` that never bounds a wait.

    Every admitted edge into the subscription is local and decided at
    publish, so its join never waits and nothing has a cutoff. T_e then only
    enters the worker lag bound L (twice the largest T_e unless
    ``max_worker_lag_ms`` is declared) and through L the retention bound.
    """
    subs: dict[tuple[str, str], list[CorrEdge]] = {}
    for e in admitted:
        subs.setdefault((e.sub_node, e.sub_topic), []).append(e)
    for (node, topic), members in sorted(subs.items()):
        if (node, topic) not in bounds.take_timeout_ms or not all(map(local_now, members)):
            continue
        lag = ("enters the max_worker_lag_ms check" if bounds.max_worker_lag_ms is not None
               else "sizes the worker lag bound L = 2 x the largest maxwait_ms")
        warnings.warn(
            f"execution config: 'maxwait_ms' on {node} '{topic}' only sizes L: its "
            f"edge(s) {', '.join(m.label() for m in members)} are local and decided when the "
            f"publish returns, so no join waits for it and no cutoff counts from it; it only "
            f"{lag} and through L the retention bound",
            UserWarning, stacklevel=2,
        )


def _warn_sync_queue_skew(admitted: list[CorrEdge], nodes: dict[str, NodeInfo],
                          rates: _CorrRates) -> None:
    """Warn when a synchronizer queue cannot hold the input delay skew.

    With link delays d0 != d1 the earlier input's messages wait |d0 - d1| in
    the policy's queue for their partner. N is the most messages that input
    can deliver within that window, ``N_e(|d0 - d1| - 1 ns)`` summed over its
    admitted edges: ``ceil(|d0 - d1| / P)`` times the burst k for a writer
    with period P. At N >= queue size the policy can evict a message that a
    run without the skew would pair. The run stays deterministic and inside
    mf-sync/2, so this is a warning.
    """
    by_cb: dict[tuple[str, str], list[CorrEdge]] = {}
    for e in admitted:
        by_cb.setdefault((e.sub_node, e.sub_callback), []).append(e)
    for node_key, node in sorted(nodes.items()):
        mf = node.message_filters
        for sync in mf.synchronizers if mf else []:
            if sync.bna_params is not None or len(sync.inputs) != 2 or not sync.queue_size:
                continue
            edges = [by_cb.get((node_key, bna_input_callback(sync.callback, m)), [])
                     for m in sync.inputs]
            delays = [{e.delay_ns for e in es} for es in edges]
            if not all(len(ds) == 1 for ds in delays):
                continue
            d0, d1 = (next(iter(ds)) for ds in delays)
            if d0 == d1:
                continue
            early = 0 if d0 < d1 else 1
            skew = abs(d0 - d1)
            try:
                n = sum(rates.edge(e, skew - 1) for e in edges[early])
            except _Unsized:
                continue
            if n < sync.queue_size:
                continue
            warnings.warn(
                f"Node {node_key!r}: RCLLF-H003 sync_queue_skew: {sync.policy} input "
                f"{sync.inputs[early]} arrives {skew / 1e6:g} ms before input "
                f"{sync.inputs[1 - early]} (link delays {sync.inputs[0]} {d0} ns, "
                f"{sync.inputs[1]} {d1} ns), and up to {n} of "
                f"its messages arrive in that time, at least the queue size {sync.queue_size}; "
                f"the synchronizer can evict messages that a run without the delay "
                f"difference would pair. Raise the queue size above {n} or give both inputs "
                f"one delay",
                UserWarning, stacklevel=2,
            )


def _check_corr_widths(e: CorrEdge) -> None:
    """Refuse a bound that does not fit its CorrEdgeSpec field.

    The emitter writes the counts into uint32_t and the times into int64_t, so
    a larger value would narrow or fail to compile in the generated C++.
    """
    fields = (("delay_ns", e.delay_ns, _INT64_MAX), ("timeout_ns", e.timeout_ns, _INT64_MAX),
              ("max_lag_ns", e.max_lag_ns, _INT64_MAX), ("burst", e.burst, _UINT32_MAX),
              ("retain", e.retain, _UINT32_MAX), ("carrier", e.carrier, _UINT32_MAX),
              ("reader_depth", e.reader_depth, _UINT32_MAX))
    for name, value, limit in fields:
        if value > limit:
            raise ValueError(
                f"correspondence edge {e.label()}: {name} = {value} exceeds the C++ field "
                f"limit {limit} ({'uint32_t' if limit == _UINT32_MAX else 'int64_t'}); "
                f"lower max_publishes_per_invocation, max_worker_lag_ms or maxwait_ms, "
                f"or raise min_input_period_ms"
            )
