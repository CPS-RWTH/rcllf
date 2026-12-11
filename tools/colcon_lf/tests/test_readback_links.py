# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0
"""Link identities the generated program registers for the read-back.

The read-back judges an after-delay per contract: a checker looks up each
``link:<src>-><dst>/<name>#after_delay`` record by ``(kind, src, dst, name)``
among the carriers the program registers. These tests generate from the
system.json files lf-generate wrote in the dev container for
``service_example`` and ``fusion_example`` (``fixtures/readback_links/``, see its
README) and check that every resolved-model link has a carrier under the same
identity, and nothing else does.
"""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from colcon_lf.generation.lf_generator import generate_lf_system
from colcon_lf.generation.readback_links import class_rows, emit_cpp, link_rows, port_rows
from colcon_lf.output.serializer import deserialize_system_graph

FIXTURES = Path(__file__).parent / "fixtures" / "readback_links"
CLIENT, SERVER = "/service_example/service_client", "/service_example/service_server"
SERVICE = "/service_example/process_data"


def _system(name: str, after_delay_ns: int | None = None):
    graph = deserialize_system_graph((FIXTURES / name / "system.json").read_text())
    return generate_lf_system(graph, after_delay_ns=after_delay_ns)


def _model_links(name: str) -> set[tuple]:
    """``(kind, src, dst, name)`` of each directed link of the resolved model."""
    out = set()
    for rec in json.loads((FIXTURES / name / "resolved_model.json").read_text())["records"]:
        s = rec.get("subject") or {}
        if s.get("kind") != "link" or rec.get("property") != "after_delay":
            continue
        if s["link"] == "service":
            out |= {("service request", s["src"], s["dst"], s["name"]),
                    ("service response", s["dst"], s["src"], s["name"])}
        else:
            out.add((s["link"], s["src"], s["dst"], s["name"]))
    return out


@pytest.mark.parametrize("name", ["service_example", "fusion_example"])
def test_every_configured_link_has_one_carrier_under_its_identity(name):
    rows = link_rows(_system(name))
    keys = [(r["kind"], r["src"], r["dst"], r["name"]) for r in rows]
    assert sorted(keys) == sorted(_model_links(name))


def test_lf_carriers_name_the_destination_port():
    """The service_client's request reaches the server's ``<service>_req`` port, the
    response the client's ``<service>_resp`` port (service_example: namespace
    ``service_example``, service ``process_data``)."""
    rows = link_rows(_system("service_example"))
    assert sorted((r["kind"], r["carrier"], r["src_instance"], r["dst_instance"], r["dst_port"])
                  for r in rows) == [
        ("service request", "lf", "service_example_service_client",
         "service_example_service_server", "process_data_req"),
        ("service response", "lf", "service_example_service_server",
         "service_example_service_client", "process_data_resp"),
    ]


def test_admitted_topic_links_are_correspondence_carriers():
    """fusion_example: sensor_a publishes fusion/a, sensor_b fusion/b, and both fusion
    nodes subscribe to both, so four links, each an admitted edge."""
    rows = link_rows(_system("fusion_example"))
    assert sorted((r["src"], r["dst"], r["name"], r["carrier"]) for r in rows) == [
        ("sensor_a_node", "approx_fusion_node", "/fusion/a", "corr"),
        ("sensor_a_node", "exact_fusion_node", "/fusion/a", "corr"),
        ("sensor_b_node", "approx_fusion_node", "/fusion/b", "corr"),
        ("sensor_b_node", "exact_fusion_node", "/fusion/b", "corr"),
    ]


def test_ports_are_the_reaction_triggering_inputs():
    assert sorted(port_rows(_system("service_example"))) == [
        ("ServiceClientNode_DefaultGroup", "process_data_resp"),
        ("ServiceServerNode_DefaultGroup", "process_data_req"),
    ]


@pytest.mark.parametrize("name", ["service_example", "fusion_example"])
def test_declared_classes_are_what_the_running_program_had(name):
    """The per-class reaction counts the program declares equal the counts the
    binding's scan found in the real run (one instance per class there); lfc's
    own delay reactors are not declared. The program is generated with the
    after-delay the recorded run had (``--after-delay "1 msec"``, read from its
    admitted edges), since a d = 0 edge has one reaction fewer.
    """
    doc = json.loads((FIXTURES / name / "readback_valid.json").read_text())
    found = doc["lf_reaction_graph"]["classes"]
    delays = {e["delay_ns"] for e in doc["corr_edges"]}
    assert len(delays) <= 1, delays
    assert class_rows(_system(name, next(iter(delays), None))) == sorted(
        (c, n, 1) for c, n in found.items() if not c.startswith("__lf_"))


def test_zero_delay_in_process_edge_has_no_separate_arrive_reaction():
    """At d = 0 an admitted in-process edge runs its callback at the publication
    tag, so its arrive reaction is merged into the drain: each fusion node's group,
    with two admitted input edges, declares two reactions fewer than at 1 ms, and
    the sensors' groups, with none, declare the same."""
    zero = dict((c, n) for c, n, _ in class_rows(_system("fusion_example", 0)))
    one_ms = dict((c, n) for c, n, _ in class_rows(_system("fusion_example", 1_000_000)))
    fused = {"_approxfusionnode_defaultgroup", "_exactfusionnode_defaultgroup"}
    assert {c: one_ms[c] - zero[c] for c in fused} == {c: 2 for c in fused}
    assert {c: n for c, n in zero.items() if c not in fused} == {
        c: n for c, n in one_ms.items() if c not in fused}


def test_emitted_cpp_includes_schedule_before_class_headers():
    """The class header carries the preamble, whose wake thunks call lf_schedule."""
    includes, body = emit_cpp(_system("service_example"))
    assert includes.index('#include "include/api/schedule.h"') < includes.index(
        '#include "_serviceclientnode_defaultgroup.h"')
    assert ('  rcllf_binding::register_lf_port("_serviceclientnode_defaultgroup", '
            'offsetof(_serviceclientnode_defaultgroup_self_t, _lf__process_data_resp), '
            '"process_data_resp");') in body
    assert ('  rcllf_binding::register_lf_link({"service request", '
            f'"{CLIENT}", "{SERVER}", "{SERVICE}", "lf", '
            '"service_example_service_client", "service_example_service_server", '
            '"process_data_req", -1});') in body
