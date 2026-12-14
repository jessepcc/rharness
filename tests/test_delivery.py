"""Goal search is independent of workcell IDs, geometry, and number of carriers."""

import pytest

from rharness.contracts import Manifest, Skill
from rharness.delivery import DeliveryGraph, Station

STATIONS = [
    Station(key, key.upper(), (x, y, 0))
    for key, x, y in (
        ("shelf", 0, 0),
        ("bench", 1, 0),
        ("buffer", 1, 2),
        ("desk", 2, 0),
        ("truck", 3, 0),
    )
]


def carrier(robot, *stations, mode="autonomous", skill="place"):
    return Manifest(
        id=robot,
        policy="test",
        hardware="test",
        mode=mode,
        skills=[
            Skill(
                name=skill,
                description="Transfer",
                zones=["load"],
                effect="relocate",
                params_schema={
                    "type": "object",
                    "additionalProperties": False,
                    "required": ["source", "target"],
                    "properties": {k: {"enum": list(stations)} for k in ("source", "target")},
                },
            )
        ],
    )


def test_route_uses_live_contracts_instead_of_assigned_roles():
    fleet = [
        carrier("forklift", "desk", "truck", skill="load_box"),
        carrier("crane", "bench", "buffer", "desk"),
        carrier("picker", "shelf", "bench", "buffer"),
        carrier("manual", "shelf", "truck", mode="teleop"),
    ]
    graph = DeliveryGraph(STATIONS, fleet, set())
    plan = graph.plan("box", "shelf", "truck")
    assert [j.robot for j in plan.tasks] == ["picker", "crane", "forklift"]
    assert [j.params["target"] for j in plan.tasks] == ["bench", "desk", "truck"]
    assert plan.tasks[-1].skill == "load_box"
    assert [j.depends_on for j in plan.tasks] == [[], [plan.tasks[0].id], [plan.tasks[1].id]]
    assert [t.robot for t in graph.route("truck", "shelf")] == ["forklift", "crane", "picker"]
    assert len(graph.route("buffer", "desk")) == 1
    with pytest.raises(ValueError, match="already"):
        graph.plan("box", "bench", "bench")
    diversion = DeliveryGraph(STATIONS, reversed(fleet), {"bench"})
    assert diversion.route("shelf", "truck")[0].target == "buffer"
    with pytest.raises(ValueError, match="No reachable"):
        DeliveryGraph(STATIONS, fleet, {"buffer", "bench"}).route("shelf", "truck")
    with pytest.raises(ValueError, match="No reachable"):
        DeliveryGraph(STATIONS, fleet[1:], set()).route("shelf", "truck")
    with pytest.raises(ValueError, match="verified"):
        graph.route(None, "desk")


def test_cost_tracks_station_positions_and_arbitrary_new_capabilities():
    fleet = [carrier("a", "shelf", "bench", "buffer"), carrier("b", "bench", "buffer", "desk")]
    changed = [Station(s.id, s.label, (1, 4, 0)) if s.id == "bench" else s for s in STATIONS]
    assert DeliveryGraph(STATIONS, fleet, set()).route("shelf", "desk")[0].target == "bench"
    assert DeliveryGraph(changed, fleet, set()).route("shelf", "desk")[0].target == "buffer"
    fleet.append(carrier("mobile", "shelf", "desk"))
    route = DeliveryGraph(changed, fleet, set()).route("shelf", "desk")
    assert len(route) == 1 and route[0].robot == "mobile"
