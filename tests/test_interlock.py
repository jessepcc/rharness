"""Finite inductive check of the production desk guard.

State abstracts the arm's parked-and-released predicate and the vacuum's
half-space membership. Each checked substep may be interrupted. A straight
segment stays in a half-space when both endpoints are in it. When endpoints
straddle the boundary, either membership is possible after interruption.
The arm may end in either parked state. Other state is unconstrained.

Assumptions: initially the invariant holds, the arm and vacuum move serially,
every substep checks the guard before moving, and the simulated geometry and
park predicate describe the real state. Sensor evidence may change arbitrarily
between checks. This proves a discrete safety property under those assumptions;
it does not establish physical collision freedom or sensor accuracy.
"""

from itertools import product
from types import SimpleNamespace

import pytest

from rharness.interactive import DESK_X, check_desk


def allowed(*, arm, parked, outside, target_outside, clear):
    try:
        check_desk(
            arm=arm,
            parked=parked,
            outside=outside,
            target_outside=target_outside,
            clear=clear,
        )
    except ValueError:
        return False
    return True


def successors(*, arm, parked, outside, target_outside):
    if arm:
        # Arm motion or suction may change the parked-and-released predicate.
        return [(p, outside) for p in (False, True)]
    # Any interrupted position on the segment is possible, including start.
    memberships = {outside, target_outside}
    return [(parked, o) for o in memberships]


def test_desk_induction_exhaustive():
    states = list(product((False, True), repeat=2))  # parked, outside
    choices = list(product((False, True), repeat=3))  # arm, target_outside, clear
    admitted = transitions = rejected = 0
    for parked, outside in states:
        if not (parked or outside):
            continue
        for arm, target_outside, clear in choices:
            args = dict(
                arm=arm,
                parked=parked,
                outside=outside,
                target_outside=target_outside,
                clear=clear,
            )
            if not allowed(**args):
                rejected += 1
                continue
            admitted += 1
            # Desk involvement requires fresh clear evidence at this step.
            assert clear or not (arm or not outside or not target_outside), args
            for p, o in successors(
                arm=arm, parked=parked, outside=outside, target_outside=target_outside
            ):
                transitions += 1
                assert p or o, (args, p, o)
    # Counts also detect accidental vacuity or an incomplete enumeration.
    assert (admitted, rejected, transitions) == (11, 13, 17)


def test_interlock_progress_and_sensor_change():
    # Witness includes interrupted entry, resumed entry, exit and arm movement.
    state = (True, True)
    steps = [
        # arm, target_outside, clear, next parked, next outside
        (False, False, True, True, True),
        (False, False, True, True, False),
        (False, True, True, True, True),
        (True, True, True, False, True),
        (True, True, True, True, True),
    ]
    for arm, target_outside, clear, p, o in steps:
        parked, outside = state
        args = dict(arm=arm, parked=parked, outside=outside, target_outside=target_outside)
        assert allowed(**args, clear=clear)
        assert (p, o) in successors(**args)
        state = (p, o)
    assert state == (True, True)
    # Evidence may disappear or become occupied between any two checks.
    assert not allowed(arm=False, parked=True, outside=False, target_outside=False, clear=False)
    assert not allowed(arm=True, parked=False, outside=True, target_outside=True, clear=False)
    assert not allowed(arm=False, parked=False, outside=True, target_outside=False, clear=True)


@pytest.mark.parametrize(
    "readings, permitted",
    [
        ([("fresh", False), ("fresh", False)], True),
        ([("fresh", False), ("fresh", True)], False),
        ([("fresh", False), ("stale", None)], False),
        ([("missing", None), ("fresh", False)], False),
    ],
)
def test_scene_checks_all_configured_desk_wifi_sources(readings, permitted):
    # Exercise the production sensor-to-guard adapter without starting a scene.
    from rharness.interactive_scene import InteractiveScene
    from rharness.sim import VACUUM

    observations = [
        SimpleNamespace(
            kind="wifi_occupancy",
            zone="desk",
            status=status,
            occupancy=None if occupied is None else SimpleNamespace(occupied=occupied),
        )
        for status, occupied in readings
    ]
    # Other sensor kinds and zones cannot supply desk clearance.
    observations += [
        SimpleNamespace(kind="camera", zone="desk", status="missing", occupancy=None),
        SimpleNamespace(kind="wifi_occupancy", zone="hall", status="missing", occupancy=None),
    ]
    scene = InteractiveScene.__new__(InteractiveScene)
    scene.sensors = SimpleNamespace(observations=lambda: observations)
    scene._parked = lambda: True
    scene._xy = lambda robot: (DESK_X - 1 if robot == VACUUM else DESK_X, 0)
    if permitted:
        scene._check(VACUUM, DESK_X + 1)
    else:
        with pytest.raises(ValueError, match="fresh, unoccupied"):
            scene._check(VACUUM, DESK_X + 1)


def test_sensor_loss_between_substeps_blocks_next_step():
    from rharness.interactive_scene import InteractiveScene
    from rharness.sensors import SensorSource, SensorStore, WifiOccupancy
    from rharness.sim import VACUUM

    time = [100.0]
    store = SensorStore(
        [SensorSource(id="wifi", kind="wifi_occupancy", provenance="simulated", zone="desk")],
        clock=lambda: time[0],
        monotonic=lambda: time[0],
    )
    scene = InteractiveScene.__new__(InteractiveScene)
    scene.sensors = store
    scene._parked = lambda: True
    scene._xy = lambda robot: (DESK_X + 0.01, 0) if robot == VACUUM else (DESK_X, 0)

    store.put_wifi("wifi", time[0], WifiOccupancy(occupied=False))
    scene._check(VACUUM, DESK_X + 1)
    time[0] += 0.1
    store.put_wifi("wifi", time[0], WifiOccupancy(occupied=True))
    with pytest.raises(ValueError, match="fresh, unoccupied"):
        scene._check(VACUUM, DESK_X + 1)
    time[0] += 3
    assert store.observe("wifi").metadata.status == "stale"
    with pytest.raises(ValueError, match="fresh, unoccupied"):
        scene._check(VACUUM, DESK_X + 1)
    store.put_wifi("wifi", time[0], WifiOccupancy(occupied=False))
    scene._check(VACUUM, DESK_X + 1)
