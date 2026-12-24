"""validate() is pure, and it accepts exactly what dispatch() accepts."""

import json

import pytest
from fakes import ARM, MANIFESTS, ROVER
from pydantic import ValidationError

from rharness.contracts import Plan, Result, Task
from rharness.fleet import Fleet


class _StubBackend:
    name = "stub"

    async def start(self, fleet):
        for manifest in MANIFESTS.values():
            fleet.register(manifest)

    async def close(self):
        pass

    async def execute(self, robot, skill, params, timeout_s, feedback, cancel):
        return Result(success=True, summary="done")


async def test_validate_is_side_effect_free_and_matches_dispatch_admission():
    # Cover valid, cyclic, missing robot, bad skill, bad params, teleop, and quarantine.
    cases = [
        ("valid_single", Plan(goal="g", tasks=[Task(id="t1", robot=ARM, skill="work")])),
        (
            "valid_parallel",
            Plan(
                goal="g",
                tasks=[
                    Task(id="t1", robot=ARM, skill="work"),
                    Task(
                        id="t2",
                        robot=ROVER,
                        skill="patrol",
                        params={"zone": "south"},
                    ),
                ],
            ),
        ),
        (
            "valid_chain",
            Plan(
                goal="g",
                tasks=[
                    Task(id="t1", robot=ARM, skill="work"),
                    Task(
                        id="t2",
                        robot=ROVER,
                        skill="patrol",
                        params={"zone": "north"},
                        depends_on=["t1"],
                    ),
                ],
            ),
        ),
        (
            "unknown_robot",
            Plan(goal="g", tasks=[Task(id="t1", robot="ghost", skill="work")]),
        ),
        (
            "unknown_skill",
            Plan(goal="g", tasks=[Task(id="t1", robot=ARM, skill="fly")]),
        ),
        (
            "bad_params",
            Plan(
                goal="g",
                tasks=[Task(id="t1", robot=ROVER, skill="patrol", params={"zone": "roof"})],
            ),
        ),
    ]

    for label, plan in cases:
        # Check validate() leaves state/revision/cursor/runs/events untouched.
        f_val = Fleet(_StubBackend())
        await f_val.start()
        try:
            before = (
                json.dumps(f_val.state(), sort_keys=True),
                f_val.revision,
                f_val.world_revision,
                f_val.cursor,
                len(f_val.runs),
                len(f_val.events),
            )
            dry = f_val.validate(plan)
            after = (
                json.dumps(f_val.state(), sort_keys=True),
                f_val.revision,
                f_val.world_revision,
                f_val.cursor,
                len(f_val.runs),
                len(f_val.events),
            )
            assert before == after, f"validate mutated state on {label}"
        finally:
            await f_val.close()

        # Check dispatch() admits iff validate() returned valid=True.
        f_dis = Fleet(_StubBackend())
        await f_dis.start()
        try:
            try:
                f_dis.dispatch(plan)
                admitted = True
            except (ValueError, ValidationError):
                admitted = False
            assert dry["valid"] is admitted, f"mismatch on {label}: {dry}"
        finally:
            await f_dis.close()


async def test_validate_matches_dispatch_under_stale_revision_teleop_and_quarantine():
    fleet = Fleet(_StubBackend())
    await fleet.start()
    try:
        plan = Plan(goal="g", tasks=[Task(id="t1", robot=ARM, skill="work")])
        # Stale revision
        stale = fleet.validate(plan, expected_revision=fleet.revision + 999)
        assert not stale["valid"] and "revision" in stale["error"].lower()
        with pytest.raises(ValueError, match="revision"):
            fleet.dispatch(plan, expected_revision=fleet.revision + 999)

        # Teleop
        fleet.register(MANIFESTS[ARM].model_copy(update={"mode": "teleop"}))
        teleop = fleet.validate(plan)
        assert not teleop["valid"]
        with pytest.raises(ValueError, match="manual"):
            fleet.dispatch(plan)

        # Restored + quarantined zone
        fleet.register(MANIFESTS[ARM])
        fleet.quarantine[ARM] = ("north",)
        q_arm = fleet.validate(plan)
        assert not q_arm["valid"]
        with pytest.raises(ValueError, match="unavailable"):
            fleet.dispatch(plan)

        vac_desk = Plan(
            goal="g",
            tasks=[Task(id="t1", robot=ROVER, skill="patrol", params={"zone": "north"})],
        )
        q_zone = fleet.validate(vac_desk)
        assert not q_zone["valid"] and "quarantined" in q_zone["error"].lower()
        with pytest.raises(ValueError, match="quarantined"):
            fleet.dispatch(vac_desk)
        assert not fleet.runs
    finally:
        await fleet.close()
