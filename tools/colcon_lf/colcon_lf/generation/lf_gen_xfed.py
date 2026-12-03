# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0

"""Cross-federate correspondence rows of the LF generator.

Concern: the federation context of a correspondence edge (``XfedContext``),
the cross-federate refusal of one edge and the zero-link, flush and split-drain
rules of a cross-federate link. Split out of ``lf_generator``;
``lf_generator`` re-exports every name.
"""

from __future__ import annotations

import os
from collections.abc import Callable
from dataclasses import dataclass

from colcon_lf.generation.lf_model import CorrEdge
from colcon_lf.generation.lf_naming import topic_to_port_name
from colcon_lf.generation.node_identity import NodeIdentity
from colcon_lf.node_analysis.models import (
    NodeInfo,
    SubscriberInfo,
)
from colcon_lf.generation.lf_gen_common import (
    _sub_port_name,
    bna_input_callback,
    _endpoint_port_names,
)


@dataclass
class XfedContext:
    """The federation a system-wide admission runs against (D3).

    ``node_federate`` maps a node key to its federate, ``link_after_ns`` gives
    the after of a cross-federate stub link from its ``inst.port`` ends
    (``FederationMap.after_ns_for``), ``decentralized`` is the coordination.
    """

    node_federate: dict[str, str]
    link_after_ns: Callable[[str, str, int | None], int]
    decentralized: bool
    nodes: dict[str, NodeInfo]
    key_to_instance: dict[str, str]

    def federate(self, node_key: str) -> str | None:
        return self.node_federate.get(node_key)

    def after_ns(
        self, edge: CorrEdge, sub_info: SubscriberInfo | None,
        scopes: dict[str, NodeIdentity] | None = None,
    ) -> int:
        """The after of *edge*'s federate link, keyed like ``_build_connections``."""
        return self.link_after_ns(*self.link_ports(edge, sub_info, scopes), edge.delay_ns)

    def link_ports(
        self, edge: CorrEdge, sub_info: SubscriberInfo | None,
        scopes: dict[str, NodeIdentity] | None = None,
    ) -> tuple[str, str]:
        """The ``inst.port`` ends *edge*'s after is looked up by."""
        scopes = scopes or {}
        short_topic = edge.topic.rstrip("/").rsplit("/", 1)[-1]
        pub, sub = self.nodes.get(edge.pub_node), self.nodes.get(edge.sub_node)
        pub_ports = _endpoint_port_names(
            edge.topic, pub.publishers if pub else [], scope=scopes.get(edge.pub_node),
        )
        pub_port = pub_ports[0] if pub_ports else topic_to_port_name(short_topic)
        sub_ports = _endpoint_port_names(
            edge.topic, sub.subscribers if sub else [], sub, scope=scopes.get(edge.sub_node),
        )
        sub_port = sub_ports[0] if sub_ports else _sub_port_name(sub, short_topic)
        return (
            f"{self.key_to_instance.get(edge.pub_node, edge.pub_node)}.{pub_port}",
            f"{self.key_to_instance.get(edge.sub_node, edge.sub_node)}.{sub_port}",
        )


def _bna_input_callbacks(node_info: NodeInfo | None) -> set[str]:
    """The synthetic callbacks of *node_info*'s BNA sync inputs."""
    mf = node_info.message_filters if node_info is not None else None
    return {
        bna_input_callback(sync.callback, member)
        for sync in (mf.synchronizers if mf else []) if sync.bna_params is not None
        for member in sync.inputs
    }


def _xfed_refusal(edge: CorrEdge, pub: NodeInfo, xfed: XfedContext) -> str | None:
    """Cross-federate admission on top of the in-process rules (D10).

    A decentralized edge is admitted like a centralized one, its
    late records are reported lost by the binding. A BNA input over it is admitted too; a lost record decides
    through the engine's missing report, and with ``max_stamp_lag`` declared it
    raises the input's watermark to its publish tag minus the lag.
    """
    # The flush sender sends the records of t at t + 1 ns over a
    # link of after d - 1 ns, which must stay positive (`after 0` would keep
    # the microstep), so it needs d >= 2 ns. The default sender sends at
    # the publishing tag over `after d` and admits every d >= 0 (d = 0 is a
    # plain zero-delay link landing on (t, m), or (t, m + 1) when
    # decentralized; d >= 1 ns on (t + d, k)).
    if 0 < edge.delay_ns < 2 and xfed_flush(edge.delay_ns, xfed.decentralized):
        return "xfed_flush_min"
    # The flush message carries a COMPLETE number like the default
    # send (one per time), so a lost flush message is a CONTROL_FAILURE at the
    # receiver and flush edges are admitted again (they were refused in an earlier version).
    return None


def xfed_zero_link(delay_ns: int, decentralized: bool) -> bool:
    """Whether a cross-federate edge's record link is a plain zero-delay connection.

    A centralized d = 0 link has no ``after``, so its records land on their
    publication tag (t, m) on both sides; a decentralized one keeps ``after
    0`` and (t, m + 1). The link's ``after`` (``verb.generate``) and the
    egress row's ``zero_link`` flag both follow this.
    """
    return delay_ns == 0 and not decentralized and not xfed_flush(delay_ns, decentralized)


def xfed_flush(delay_ns: int, decentralized: bool) -> bool:
    """Whether a cross-federate edge sends through the t + 1 ns flush.

    Default no: the publishing reaction sends each
    microstep's records itself over ``after d``. With d = 0 they land on
    (t, m) over a plain zero-delay connection when centralized,
    on (t, m + 1) over ``after 0`` when decentralized; with d > 0 the k-th message of one time t lands
    on (t + d, k), because the receiver defers a colliding network event past
    the queued ones (reactor-c patch 0002) and, under centralized
    coordination, the RTI grants (t + d, 0) only after the sender has left
    time t, so all of them are queued first.

    The flush stays where that grant argument fails: under decentralized
    coordination a later message of time t can come after the receiver ran
    (t + d, 0) and be tardy, so the sender waits until time t is over (t + 1
    ns, the smallest later time) and sends one message per time. Escape:
    ``RCLLF_XFED_FLUSH=1`` at generation time uses the flush for every d > 0
    edge (the earlier sender), kept for one release.
    """
    if delay_ns <= 0:
        return False
    return decentralized or os.environ.get("RCLLF_XFED_FLUSH", "") == "1"


def xfed_split_drain() -> bool:
    """Escape to the earlier receiver, kept for one release.

    ``RCLLF_XFED_SPLIT_DRAIN=1`` at generation time gives every cross-federate
    member of a subscription its own arrive reaction that wakes a separate
    drain reaction one microstep later. Off by default: that path delivers a
    cross-federate record one microstep later than one process, and refuses a
    record that arrives at a timeout stop tag.
    """
    return os.environ.get("RCLLF_XFED_SPLIT_DRAIN", "") == "1"
