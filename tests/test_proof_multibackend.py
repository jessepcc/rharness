"""Formal ownership, cross-backend exclusion and order-preservation checks for CompositeBackend."""

import asyncio

import pytest
from z3 import And, Bool, Not, Or, Solver, sat, unsat

from rharness.contracts import Entity, Manifest, Plan, Result, Skill, Task
from rharness.fleet import CompositeBackend, Fleet


def _manifest(robot: str, zone: str = "shared") -> Manifest:
    return Manifest(
        id=robot,
        policy="test",
        hardware="sim",
        skills=[
            Skill(
                name="work",
                description="Work in shared zone.",
                params_schema={"type": "object", "properties": {}, "additionalProperties": False},
                zones=[zone],
            )
        ],
    )


class _SubBackend:
    def __init__(self, robot_id: str, zone: str = "shared", entity_id: str | None = None):
        self.robot_id = robot_id
        self.zone = zone
        self.entity_id = entity_id
        self.seen_orders: list[list[str]] = []
        self.pending: dict[str, asyncio.Future] = {}
        self.started = asyncio.Queue()
        self.closed = False

    async def start(self, fleet):
        self.fleet = fleet
        fleet.register(_manifest(self.robot_id, self.zone))
        if self.entity_id:
            fleet.set_entities(
                [Entity(id=self.entity_id, kind="item", label=self.entity_id, zone=self.zone)]
            )

    async def close(self):
        self.closed = True

    def validate_plan(self, tasks: list[Task]) -> None:
        self.seen_orders.append([t.id for t in tasks])

    async def execute(self, robot, skill, params, timeout_s, feedback, cancel):
        fut = asyncio.get_running_loop().create_future()
        self.pending[robot] = fut
        self.started.put_nowait(robot)
        try:
            return await fut
        finally:
            self.pending.pop(robot, None)

    def complete(self, robot: str, success: bool = True) -> None:
        self.pending[robot].set_result(Result(success=success, summary="ok"))


def test_z3_exclusive_ownership_model():
    """No robot ID can be owned by two distinct backends simultaneously."""
    own_a, own_b = Bool("own_a"), Bool("own_b")
    reg_a, reg_b = Bool("reg_a"), Bool("reg_b")
    own_a_n, own_b_n = Bool("own_a_n"), Bool("own_b_n")
    inv = Not(And(own_a, own_b))
    step = And(
        Not(And(reg_a, reg_b)),
        Or(Not(reg_a), Not(own_b)),
        Or(Not(reg_b), Not(own_a)),
        own_a_n == Or(own_a, reg_a),
        own_b_n == Or(own_b, reg_b),
    )
    s = Solver()
    s.set(timeout=10_000)
    s.add(inv, step)
    assert s.check() == sat
    s.add(And(own_a_n, own_b_n))
    assert s.check() == unsat


async def test_composite_exclusive_ownership_blocks_spoofing_and_merges_entities():
    a = _SubBackend("robot_a", entity_id="item_a")
    b = _SubBackend("robot_b", entity_id="item_b")
    fleet = Fleet([a, b])
    assert isinstance(fleet.backend, CompositeBackend)
    await fleet.start()
    try:
        # M1: Backend B cannot overwrite or spoof robot_a.
        with pytest.raises(ValueError, match="already owned"):
            b.fleet.register(_manifest("robot_a"))
        b.fleet.observe("robot_a", pose=[99.0, 99.0, 0.0])
        assert fleet.robots["robot_a"].pose == []
        # Entities from both backends coexist (namespaced).
        assert set(fleet.entities) == {"item_a", "item_b"}
    finally:
        await fleet.close()
    assert a.closed and b.closed


async def test_composite_cross_backend_zone_exclusion_and_topological_validation():
    a = _SubBackend("robot_a", zone="shared")
    b = _SubBackend("robot_b", zone="shared")
    fleet = Fleet([a, b])
    await fleet.start()
    try:
        # M3: Reverse-ordered input plan yields topological slices per backend.
        plan = Plan(
            goal="cross-backend",
            tasks=[
                Task(id="a2", robot="robot_a", skill="work", depends_on=["b1"]),
                Task(id="b1", robot="robot_b", skill="work", depends_on=["a1"]),
                Task(id="a1", robot="robot_a", skill="work"),
            ],
        )
        dry = fleet.validate(plan)
        assert dry["valid"] is True and dry["order"] == ["a1", "b1", "a2"]
        assert a.seen_orders[-1] == ["a1", "a2"]
        assert b.seen_orders[-1] == ["b1"]

        # M2: Shared zone exclusion across backends.
        run = fleet.dispatch(plan)
        assert await asyncio.wait_for(a.started.get(), timeout=1) == "robot_a"
        assert fleet.resources()[1] == {"shared": "robot_a"}
        assert b.started.empty()
        a.complete("robot_a")
        assert await asyncio.wait_for(b.started.get(), timeout=1) == "robot_b"
        assert fleet.resources()[1] == {"shared": "robot_b"}
        b.complete("robot_b")
        assert await asyncio.wait_for(a.started.get(), timeout=1) == "robot_a"
        a.complete("robot_a")
        await asyncio.sleep(0)
        assert run.status == "succeeded"

        # M2 quarantine latching across backends + operator clearance.
        r1 = fleet.dispatch(Plan(goal="q1", tasks=[Task(id="x", robot="robot_a", skill="work")]))
        await asyncio.wait_for(a.started.get(), timeout=1)
        a.pending["robot_a"].set_exception(RuntimeError("lost wire"))
        await asyncio.sleep(0)
        assert r1.status == "failed" and "robot_a" in fleet.quarantine
        with pytest.raises(ValueError, match="quarantined"):
            fleet.dispatch(Plan(goal="q2", tasks=[Task(id="y", robot="robot_b", skill="work")]))
        fleet.clear_quarantine("robot_a", reason="verified stopped")
        r2 = fleet.dispatch(Plan(goal="q3", tasks=[Task(id="y", robot="robot_b", skill="work")]))
        await asyncio.wait_for(b.started.get(), timeout=1)
        b.complete("robot_b")
        await asyncio.sleep(0)
        assert r2.status == "succeeded"
    finally:
        await fleet.close()


def test_composite_rejects_empty_and_reserved_telemetry():
    with pytest.raises(ValueError, match="at least one"):
        Fleet([])

    class BadTelemetry(_SubBackend):
        def telemetry(self):
            return {"robots": []}

    comp = CompositeBackend([BadTelemetry("r1")])
    with pytest.raises(ValueError, match="reserved"):
        comp.telemetry()
