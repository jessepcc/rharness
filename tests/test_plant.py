"""Physics and fairness of the simulated incidents, without robots or rendering."""

import numpy as np
import pytest

from rharness.sim import plant as p


def settle(plant: p.Plant, seconds: float = 20) -> None:
    for _ in range(int(seconds / 0.05)):
        plant.step(0.05)


def test_every_incident_is_consistent_and_reproducible():
    seen = set()
    for seed in range(300):
        incident = p.Incident.generate(seed)
        assert incident == p.Incident.generate(seed)
        leak = incident.leak_section
        # The permitted plume is never beside the leak, and the open point never isolates it.
        assert abs(incident.vent_section - leak) > 1
        assert incident.open_point not in (leak, leak + 1)
        # The failed detector is not the one that shows the permitted plume.
        assert incident.offline_detector != incident.vent_section
        seen.add((leak, incident.open_point))
    assert {leak for leak, _ in seen} == set(p.SECTIONS)
    assert {point for _, point in seen} == {3, 4, 5}


def test_flow_balance_shows_the_leaking_leg():
    for seed in range(20):
        incident = p.Incident.generate(seed)
        plant = p.Plant(incident)
        north, south = plant.feeds
        draw = plant.draw
        split = incident.open_point - 1
        excess = {"north": north - draw[:split].sum(), "south": south - draw[split:].sum()}
        leg = "north" if incident.leak_section <= split else "south"
        assert max(excess, key=excess.get) == leg
        assert excess[leg] == pytest.approx(plant.leak_rate, rel=0.02)
        assert min(excess.values()) == pytest.approx(0, abs=1e-4)


@pytest.mark.parametrize("seed", range(6))
def test_isolation_needs_both_valves_and_the_ring_restores_the_rest(seed):
    incident = p.Incident.generate(seed)
    plant = p.Plant(incident)
    leak = incident.leak_section
    assert not plant.isolated and all(plant.supplied())
    plant.opening[:] = 1.0
    plant.opening[leak - 1] = 0.0
    settle(plant)
    # One closed valve only moves the open point: gas still arrives around the ring.
    assert not plant.isolated and plant.leak_rate > 0.03
    plant.opening[leak] = 0.0
    settle(plant, 120)  # The gas already inside the section still has to escape.
    assert plant.isolated and plant.leak_rate < 1e-3
    assert [ok for s, ok in enumerate(plant.supplied(), 1) if s != leak] == [True] * 5


def test_gas_is_strongest_downwind_of_its_source():
    plant = p.Plant(p.Incident.generate(5))
    source = plant.incident.leak_xyz
    wind = plant.wind / np.linalg.norm(plant.wind)
    downwind, upwind = plant.lel(np.array([source + 1.5 * wind, source - 1.5 * wind]))
    assert downwind > 5 * max(upwind, 1)
