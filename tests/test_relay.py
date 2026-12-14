"""Real MuJoCo motion and contact checks with no renderer or wall-clock sleeps."""

from math import dist

import pytest

from rharness.delivery import DeliveryGraph
from rharness.relay_scene import RelayScene


def transfer(scene, leg):
    return scene.plan(leg.robot, leg.skill, {"source": leg.source, "target": leg.target})


def test_round_trips_change_roles_and_avoid_blocked_pads():
    first_arms, handoffs = set(), set()
    for seed in range(12):
        scene = RelayScene(seed)
        src = scene.location()
        for dest in (scene.destination, src):
            graph = DeliveryGraph(
                scene.stations.values(), scene.manifests().values(), scene.blocked
            )
            legs = graph.route(scene.location(), dest)
            assert len(legs) == 2 and legs[0].robot != legs[1].robot
            assert graph.reach[legs[0].source].isdisjoint(graph.reach[dest])
            first_arms.add(legs[0].robot)
            pad = legs[0].target
            handoffs.add(pad)
            assert pad not in scene.blocked and pad == legs[1].source
            for leg in legs:
                assert scene.location() == leg.source and scene.holder() is None
                before = scene.parcel()["xyz"]
                held = False
                progress = 0
                for step, _ in transfer(scene, leg):
                    assert progress <= step <= 1
                    progress = step
                    parcel = scene.parcel()
                    # No step may teleport the box between stations.
                    assert dist(parcel["xyz"], before) < 0.22
                    before = parcel["xyz"]
                    if parcel["held_by"]:
                        held = True
                        assert parcel["held_by"] == leg.robot
                        assert parcel["at"] is None
                assert held and progress == 1 and scene.location() == leg.target
                assert scene.holder() is None
            scene.style(src, {pad})
    assert len(first_arms) == 2 and len(handoffs) > 1


def test_no_false_success_if_suction_is_lost_or_source_changes():
    scene = RelayScene(42)
    graph = DeliveryGraph(scene.stations.values(), scene.manifests().values(), set())
    first, second = graph.route(scene.location(), scene.destination)
    with pytest.raises(ValueError, match="source"):
        next(transfer(scene, second))
    scene.style(scene.destination, {first.target})
    with pytest.raises(ValueError, match="blocked"):
        next(transfer(scene, first))
    scene.style(scene.destination, set())
    motion = transfer(scene, first)
    for _, phase in motion:
        if phase == "Carrying parcel":
            scene.data.eq_active[:] = False
            break
    with pytest.raises(ValueError, match="settle|slipped"):
        list(motion)
    assert scene.location() != first.target
    with pytest.raises(ValueError, match="source"):
        next(transfer(scene, second))


def test_mid_transfer_stop_prevents_new_motion_over_a_stranded_tool():
    scene = RelayScene(88)
    graph = DeliveryGraph(scene.stations.values(), scene.manifests().values(), set())
    first, second = graph.route(scene.location(), scene.destination)
    for _, phase in transfer(scene, first):
        if phase == "Checking release":
            scene.stop(first.robot)
            break
    assert scene.interrupted
    assert scene.location() == second.source
    with pytest.raises(ValueError, match="away from park"):
        next(transfer(scene, second))


def test_motion_accepts_a_renamed_reordered_workcell(tmp_path, monkeypatch):
    import json
    from shutil import copytree

    from rharness import cell_model

    assets = tmp_path / "assets"
    copytree(cell_model.ASSETS, assets)
    config = assets / "relay.json"
    spec = json.loads(config.read_text())
    spec["arms"].reverse()
    for n, arm in enumerate(spec["arms"]):
        arm["id"] = f"scara_{n}"
    for n, station in enumerate(spec["stations"]):
        station["id"] = f"location_{n}"
    config.write_text(json.dumps(spec))
    monkeypatch.setattr(cell_model, "ASSETS", assets)
    scene = RelayScene(5)
    graph = DeliveryGraph(scene.stations.values(), scene.manifests().values(), set())
    legs = graph.route(scene.location(), scene.destination)
    assert {leg.robot for leg in legs} == {"scara_0", "scara_1"}
    for leg in legs:
        assert list(transfer(scene, leg))[-1][0] == 1
    assert scene.location() == scene.destination
