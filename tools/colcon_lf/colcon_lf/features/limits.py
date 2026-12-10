# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
"""The stated limits of the support matrix in one shipped source.

Each limit bounds what is claimed for the features that cite it in ``evidence.EVIDENCE``
(by slug). ``docs_table`` renders them into ``docs/guarantees/support-matrix.md``, each
statement followed by links to the pages of ``LIMIT_DETAILS``.

The id of a limit (L1, L2, ...) is its position in ``LIMIT_ROWS``, counted past the
numbers in ``RETIRED_NUMBERS``. Published ids stay valid: a new limit goes at the end,
and a removed limit leaves its number in ``RETIRED_NUMBERS``.

This module imports nothing, so code that ships and the development tooling can both
read it. The evaluation pages take their limit rows from here too and add only their
evidence, so no two pages state a limit differently.
"""

from __future__ import annotations

# (slug, statement), in page order. A statement is one table cell: no line break and no
# unescaped '|'.
LIMIT_ROWS: tuple[tuple[str, str], ...] = (
    (
        'cross-federate-loss-detection',
        'Loss detection holds in one process, on an admitted cross-federate edge between two '
        'federates on one host (shown in the evaluation of the rcllf paper), and between '
        'federates on two hosts when the deployment declares a bound on the offset of their '
        'clocks below the edge timeout. Federates on two hosts without a declared bound are '
        'refused at the first record. A cross-federate edge that admission refuses detects no '
        'loss. A lost sample is detected at its cutoff, which costs latency but no spurious '
        'loss.',
    ),
    (
        'nav2-lifecycle-actions',
        'Running Nav2 under lfc is future work. Gazebo `/clock` against logical time is '
        'not supported. A tf2 lookup is supported only through `rcllf_tf2::AcquisitionLookup`. '
        'Action servers are supported when they send feedback and results only from callbacks '
        'that LF reactions run. A lifecycle transition completed outside LF, including '
        '`ros2 lifecycle set`, holds from a tag that follows the wall clock and so differs '
        'between runs.',
    ),
    (
        'self-loop-and-startup-qos',
        'A self-loop edge that correspondence admission refuses stays on the stub path without a '
        'logical delivery guarantee. At startup RCLLF-H001 and RCLLF-H002 are checked again on '
        'the effective QoS of the reader of every admitted and legacy edge. A subscription or '
        'publisher whose reliability the analysis did not see logs RCLLF-H000 at startup with '
        'the effective value.',
    ),
    (
        'rq1-loss-row-overload',
        'The rcllf row of the loss evaluation is "detected loss under sustained overload", not a determinism '
        'row. The per-ID gate detects every missing ID. With `take_timeout_ms` 5000 every ID is '
        'delivered, at a latency cost.',
    ),
    (
        'legacy-edge-trigger-only',
        'A legacy edge carries only a trigger, and the subscriber takes whatever sample its '
        'reader holds when the reaction runs, whatever its stamp. Its value at a tag therefore '
        'depends on the wall-clock arrival of samples. Every topic edge that correspondence '
        'admission refuses with a reason is such an edge.',
    ),
    (
        'fan-in-groups',
        'Several publishing nodes into one subscription are delivered in one order: by release '
        "tag, then by the rank of the publisher's LF instance name, then in publication order. "
        'A fan-in group is admitted or stays legacy as a whole. A writer outside the analyzed '
        'graph, such as `ros2 topic pub`, is never delivered. Under decentralized coordination '
        'the order holds only while every record arrives within its STP window, and no '
        'experiment covers this case.',
    ),
    (
        'message-filters-sync-domain',
        'A two-input `message_filters` ExactTime or ApproximateTime synchronizer is claimed '
        'only under these conditions, which the claims call the domain `mf-sync/2`. Both inputs '
        'are admitted correspondence edges, each input with one link delay (the two inputs may '
        'have different delays), each delivers at most the declared burst per tag, and the '
        'versions are `message_filters` 4.11.17 and `rclcpp` 28.1.22. Under them the converted '
        'synchronizer emits the same signal and drop stream as the stock header run off-line on '
        'the LF arrival order (publish tick plus the input delay, then input 0 before input 1, '
        'then publish order), which is not the arrival order of a stock ROS run, so the claim is '
        '"matches message_filters 4.11.17 for the LF arrival order", never "equivalent to stock '
        'ROS". An input that is a legacy edge, including an input from outside the analyzed graph '
        '(`external`), refuses generation with `RCLLF-H003 sync_input_legacy:<reason>`, an input '
        'fed by links with different delays with `sync_input_delay_mixed`. When the delay '
        'difference lets the early input deliver at least the queue size before the late input '
        'arrives, generation warns with `sync_queue_skew`. A '
        'lost or overflowing sample leaves these conditions. It is reported as `out_of_domain` '
        'and not compared. Rate bounds '
        '(`setInterMessageLowerBound`, `setMaxIntervalDuration`), three or more inputs and '
        '`LatestTime` stay refused.',
    ),
)


# Numbers of removed limits. They are never given to another limit.
RETIRED_NUMBERS: frozenset[int] = frozenset({4})

# Limit slug to the pages that hold its detail: (link text, path below docs/, with anchor).
LIMIT_DETAILS: dict[str, tuple[tuple[str, str], ...]] = {
    'cross-federate-loss-detection': (
        ('Missing messages', 'guarantees/delivery.md#when-a-message-is-missing'),
        ('Federation limits', 'guides/federation.md#known-limitations'),
    ),
    'nav2-lifecycle-actions': (
        ('tf2 lookups', 'guides/synchronizers-and-tf2.md#tf2-lookups'),
        ('Porting guide, actions', 'guides/change-your-code.md#actions'),
        ('Porting guide, lifecycle nodes', 'guides/change-your-code.md#lifecycle-nodes'),
    ),
    'self-loop-and-startup-qos': (
        ('Feedback loops', 'guarantees/delivery.md#feedback-loops'),
        ('Reader QoS', 'guarantees/delivery.md#reader-qos'),
    ),
    'legacy-edge-trigger-only': (
        ('When correspondence applies', 'guarantees/delivery.md#when-it-applies'),
        ('Stale or no message', 'guarantees/delivery.md#stale-or-no-message'),
    ),
    'message-filters-sync-domain': (
        ('Synchronizers', 'guides/synchronizers-and-tf2.md#exacttime-and-approximatetime'),
    ),
    'fan-in-groups': (
        ('Several publishers into one subscription',
         'guarantees/delivery.md#several-publishers-into-one-subscription'),
    ),
}


def numbered() -> list[tuple[str, str, str]]:
    """(id, slug, statement) of every row, the ids counted past ``RETIRED_NUMBERS``."""
    out: list[tuple[str, str, str]] = []
    number = 0
    for slug, text in LIMIT_ROWS:
        number += 1
        while number in RETIRED_NUMBERS:
            number += 1
        out.append((f"L{number}", slug, text))
    return out


def limits() -> dict[str, str]:
    """Limit id (L1, L2, ...) to its statement."""
    return {lid: text for lid, _, text in numbered()}


def limit_ids() -> dict[str, str]:
    """Limit slug to its id."""
    return {slug: lid for lid, slug, _ in numbered()}


def problems() -> list[str]:
    """Every row of ``LIMIT_ROWS`` that cannot be rendered as one table row."""
    out: list[str] = []
    seen: set[str] = set()
    for lid, slug, text in numbered():
        if slug in seen:
            out.append(f"limit slug '{slug}' appears twice in LIMIT_ROWS (second at {lid})")
        seen.add(slug)
        if not text.strip():
            out.append(f"limit '{slug}' ({lid}) has an empty statement")
        if "\n" in text:
            out.append(f"limit '{slug}' ({lid}) has a line break in its statement")
        if any(text[i] == "|" and (i == 0 or text[i - 1] != "\\") for i in range(len(text))):
            out.append(f"limit '{slug}' ({lid}) has an unescaped '|' in its statement")
    for slug in sorted(LIMIT_DETAILS.keys() - {slug for slug, _ in LIMIT_ROWS}):
        out.append(f"LIMIT_DETAILS names '{slug}', which is not in LIMIT_ROWS")
    return out
