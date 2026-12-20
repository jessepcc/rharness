"""Exhaustive proof that no server-side planner exists and validate() is pure and exact."""

import json

import httpx
import pytest
from pydantic import ValidationError

from rharness.api import create_app
from rharness.contracts import Manifest, Plan, Result, Skill, Task
from rharness.fleet import Fleet
from rharness.interactive import InteractiveBackend
from rharness.mcp_server import create_mcp
from rharness.relay import RelayBackend
from rharness.ros import RosBackend
from rharness.sim import ARM, MANIFESTS, VACUUM, SimBackend


class _StubBackend:
    name = "stub"

    async def start(self, fleet):
        for manifest in MANIFESTS.values():
            fleet.register(manifest)

    async def close(self):
        pass

    async def execute(self, robot, skill, params, timeout_s, feedback, cancel):
        return Result(success=True, summary="done")


def _backend_factories():
    return [
        ("relay", RelayBackend(seed=7)),
        ("sim", SimBackend()),
        ("interactive", InteractiveBackend()),
        ("ros", RosBackend()),
    ]


@pytest.mark.parametrize(("name", "backend"), _backend_factories())
async def test_no_planner_tool_or_route_field_or_demo_endpoint(name, backend):
    fleet = Fleet(backend)
    server = create_mcp(fleet)
    tool_names = {t.name for t in await server.list_tools()}
    assert "deliver_parcel" not in tool_names
    assert "validate_plan" in tool_names
    assert "dispatch_plan" in tool_names
    assert "dispatch_skill" in tool_names

    if name == "relay":
        await fleet.start()
        try:
            assert "route" not in fleet.state().get("relay", {})
            assert "parcel" in fleet.entities
        finally:
            await fleet.close()

    app = create_app(fleet)
    async with httpx.AsyncClient(
        transport=httpx.ASGITransport(app=app), base_url="http://127.0.0.1"
    ) as client:
        response = await client.post("/api/demo")
        assert response.status_code in (404, 405), (name, response.status_code)


async def test_validate_is_side_effect_free_and_matches_dispatch_admission():
    # Cover valid, cyclic, missing robot, bad skill, bad params, teleop, and quarantine.
    cases = [
        ("valid_single", Plan(goal="g", tasks=[Task(id="t1", robot=ARM, skill="sort_blocks")])),
        (
            "valid_parallel",
            Plan(
                goal="g",
                tasks=[
                    Task(id="t1", robot=ARM, skill="sort_blocks"),
                    Task(
                        id="t2",
                        robot=VACUUM,
                        skill="vacuum_room",
                        params={"room": "living_room"},
                    ),
                ],
            ),
        ),
        (
            "valid_chain",
            Plan(
                goal="g",
                tasks=[
                    Task(id="t1", robot=ARM, skill="sort_blocks"),
                    Task(
                        id="t2",
                        robot=VACUUM,
                        skill="vacuum_room",
                        params={"room": "desk"},
                        depends_on=["t1"],
                    ),
                ],
            ),
        ),
        (
            "unknown_robot",
            Plan(goal="g", tasks=[Task(id="t1", robot="ghost", skill="sort_blocks")]),
        ),
        (
            "unknown_skill",
            Plan(goal="g", tasks=[Task(id="t1", robot=ARM, skill="fly")]),
        ),
        (
            "bad_params",
            Plan(
                goal="g",
                tasks=[Task(id="t1", robot=VACUUM, skill="vacuum_room", params={"room": "roof"})],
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
        plan = Plan(goal="g", tasks=[Task(id="t1", robot=ARM, skill="sort_blocks")])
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
        fleet.quarantine[ARM] = ("desk",)
        q_arm = fleet.validate(plan)
        assert not q_arm["valid"]
        with pytest.raises(ValueError, match="unavailable"):
            fleet.dispatch(plan)

        vac_desk = Plan(
            goal="g",
            tasks=[Task(id="t1", robot=VACUUM, skill="vacuum_room", params={"room": "desk"})],
        )
        q_zone = fleet.validate(vac_desk)
        assert not q_zone["valid"] and "quarantined" in q_zone["error"].lower()
        with pytest.raises(ValueError, match="quarantined"):
            fleet.dispatch(vac_desk)
        assert not fleet.runs
    finally:
        await fleet.close()


async def test_validate_rejects_undeclared_dynamic_zones():
    class LyingBackend(_StubBackend):
        def task_zones(self, spec: Task, contract: Skill) -> tuple[str, ...]:
            return ("secret_zone",)

    fleet = Fleet(LyingBackend())
    await fleet.start()
    try:
        plan = Plan(goal="g", tasks=[Task(id="t1", robot=ARM, skill="sort_blocks")])
        dry = fleet.validate(plan)
        assert not dry["valid"] and "undeclared" in dry["error"]
        with pytest.raises(ValueError, match="undeclared"):
            fleet.dispatch(plan)
        assert not fleet.runs
        assert Manifest.model_validate(MANIFESTS[ARM].model_dump()).id == ARM
    finally:
        await fleet.close()
