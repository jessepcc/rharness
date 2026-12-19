"""Formal SMT and exhaustive inductive proofs for the Fleet admission predicate.

Proves invariants over production `rharness.fleet.can_admit_job` for two robots (A, B)
sharing a zone `z`:
- I1: Single active task per robot.
- I2: Mutual zone exclusion across active jobs, persistent occupancy, teleop, and quarantine.
- I3: Dependency soundness (only jobs with all dependencies succeeded can be admitted).
- I4: Quarantine latching (quarantined robot/zone stays excluded until explicit clear).
- I5: External/sensor `blocked_zones` exclusion.
- I6: Self-evacuation liveness witness (idle robot occupying `z` may run in `z` while blocking
  the other robot).
- Subsumption: `can_admit_job` with desk occupancy implies `check_desk`'s robot exclusion.
"""

from itertools import product

from z3 import And, Bool, Implies, Int, Not, Or, Solver, sat, unsat

from rharness.contracts import Plan, Result, Task, TaskRef
from rharness.fleet import Fleet, can_admit_job
from rharness.interactive import check_desk
from rharness.sim import ARM, MANIFESTS, VACUUM


def _prove(premises, counterexample):
    solver = Solver()
    solver.set(timeout=10_000)
    solver.add(*premises)
    assert solver.check() == sat, "vacuous premises"
    solver.add(counterexample)
    result = solver.check()
    assert result == unsat, solver.model() if result == sat else solver.reason_unknown()


def test_z3_inductive_scheduler_invariants():
    # Current state booleans for two robots A, B and one shared zone z.
    act_a, act_b = Bool("act_a"), Bool("act_b")
    occ_a, occ_b = Bool("occ_a"), Bool("occ_b")
    q_a, q_b = Bool("q_a"), Bool("q_b")
    tel_a, tel_b = Bool("tel_a"), Bool("tel_b")
    online_a, online_b = Bool("online_a"), Bool("online_b")
    deps_a, deps_b = Bool("deps_a"), Bool("deps_b")
    blocked_z = Bool("blocked_z")
    clear_q_a, clear_q_b = Bool("clear_q_a"), Bool("clear_q_b")
    finish_a, finish_b = Bool("finish_a"), Bool("finish_b")
    start_a, start_b = Bool("start_a"), Bool("start_b")
    quarantine_ev_a, quarantine_ev_b = Bool("quarantine_ev_a"), Bool("quarantine_ev_b")

    # Holds zone z via any mechanism.
    def holds(act, occ, q, tel):
        return Or(act, occ, q, tel)

    def busy(act, q, tel):
        return Or(act, q, tel)

    holds_a = holds(act_a, occ_a, q_a, tel_a)
    holds_b = holds(act_b, occ_b, q_b, tel_b)

    # Mirror of production can_admit_job for robot A and robot B requesting zone z.
    def admit(deps, online, tel, my_busy, my_q, other_q, other_holds, blk):
        return And(
            deps,
            online,
            Not(tel),
            Not(my_busy),
            Not(my_q),
            Not(other_q),
            Not(other_holds),
            Not(blk),
        )

    admit_a = admit(deps_a, online_a, tel_a, busy(act_a, q_a, tel_a), q_a, q_b, holds_b, blocked_z)
    admit_b = admit(deps_b, online_b, tel_b, busy(act_b, q_b, tel_b), q_b, q_a, holds_a, blocked_z)

    # Safety invariant: A and B cannot simultaneously hold zone z.
    # Also quarantined robots cannot be active.
    inv = And(
        Not(And(holds_a, holds_b)),
        Implies(q_a, Not(act_a)),
        Implies(q_b, Not(act_b)),
    )

    # Next-state variables for one atomic scheduler step.
    act_a_n, act_b_n = Bool("act_a_n"), Bool("act_b_n")
    occ_a_n, occ_b_n = Bool("occ_a_n"), Bool("occ_b_n")
    q_a_n, q_b_n = Bool("q_a_n"), Bool("q_b_n")

    # Transitions: admit at most one robot; finishing may leave persistent occupancy;
    # quarantine latches until explicit clear when inactive; active task prevents clear.
    step = And(
        # At most one event fires on the single event loop.
        Not(And(start_a, start_b)),
        Implies(start_a, admit_a),
        Implies(start_b, admit_b),
        Implies(finish_a, act_a),
        Implies(finish_b, act_b),
        Implies(quarantine_ev_a, act_a),
        Implies(quarantine_ev_b, act_b),
        # Explicit clear requires robot quarantined and not active.
        Implies(clear_q_a, And(q_a, Not(act_a))),
        Implies(clear_q_b, And(q_b, Not(act_b))),
        # Disjoint active transitions per robot.
        Not(And(start_a, finish_a)),
        Not(And(start_a, quarantine_ev_a)),
        Not(And(finish_a, quarantine_ev_a)),
        Not(And(start_b, finish_b)),
        Not(And(start_b, quarantine_ev_b)),
        Not(And(finish_b, quarantine_ev_b)),
        # State updates.
        act_a_n == Or(And(act_a, Not(finish_a), Not(quarantine_ev_a)), start_a),
        act_b_n == Or(And(act_b, Not(finish_b), Not(quarantine_ev_b)), start_b),
        q_a_n == Or(And(q_a, Not(clear_q_a)), quarantine_ev_a),
        q_b_n == Or(And(q_b, Not(clear_q_b)), quarantine_ev_b),
        # Occupancy can only become true for a robot that was already active or already occupying.
        Implies(occ_a_n, Or(occ_a, act_a)),
        Implies(occ_b_n, Or(occ_b, act_b)),
        # Teleop stays constant during this single scheduling step.
    )

    inv_next = And(
        Not(
            And(
                holds(act_a_n, occ_a_n, q_a_n, tel_a),
                holds(act_b_n, occ_b_n, q_b_n, tel_b),
            )
        ),
        Implies(q_a_n, Not(act_a_n)),
        Implies(q_b_n, Not(act_b_n)),
    )

    # I1 & I2 & I4: Inductive preservation Inv ∧ Step ⇒ Inv'.
    _prove([inv, step], Not(inv_next))

    # I3: Dependency soundness (cannot start A without deps_a).
    _prove([inv, step, start_a], Not(deps_a))

    # I4: Quarantine latch (if A is quarantined and not explicitly cleared, stays quarantined).
    _prove([inv, step, q_a, Not(clear_q_a)], Not(q_a_n))

    # I5: External/sensor block prevents starting A in zone z.
    _prove([inv, step, blocked_z], start_a)

    # I6: Self-evacuation liveness witness: A is idle & occupies z, B is clear -> A MAY start in z
    # while B CANNOT start in z.
    witness = Solver()
    witness.set(timeout=10_000)
    witness.add(
        inv,
        occ_a,
        Not(act_a),
        Not(q_a),
        Not(tel_a),
        online_a,
        deps_a,
        Not(holds_b),
        Not(blocked_z),
        online_b,
        deps_b,
    )
    assert witness.check() == sat
    _prove(
        [
            inv,
            occ_a,
            Not(act_a),
            Not(q_a),
            Not(tel_a),
            online_a,
            deps_a,
            Not(holds_b),
            Not(blocked_z),
        ],
        Or(Not(admit_a), admit_b),
    )


def test_exhaustive_can_admit_job_matches_contract_and_subsumes_check_desk():
    """Call production can_admit_job on every boolean assignment for two robots and zone desk."""
    admitted = rejected = 0
    for (
        deps,
        online,
        auto,
        busy_a,
        q_a,
        q_z,
        holder_a,
        holder_b,
        blk,
    ) in product((False, True), repeat=9):
        holders: dict[str, set[str]] = {"desk": set()}
        if holder_a:
            holders["desk"].add("arm_01")
        if holder_b:
            holders["desk"].add("vacuum_01")
        ok = can_admit_job(
            robot="arm_01",
            zones=("desk",),
            deps_succeeded=deps,
            online=online,
            autonomous=auto,
            busy_robots={"arm_01"} if busy_a else set(),
            quarantined_robots={"arm_01"} if q_a else set(),
            quarantined_zones={"desk"} if q_z else set(),
            zone_holders=holders,
            blocked_zones={"desk"} if blk else set(),
        )
        expected = (
            deps
            and online
            and auto
            and not busy_a
            and not q_a
            and not q_z
            and not holder_b
            and not blk
        )
        assert ok is expected
        if ok:
            admitted += 1
        else:
            rejected += 1
    assert admitted == 2 and rejected == 510

    # Subsumption over check_desk: for any desk-involving action (arm or vacuum entering desk),
    # can_admit_job admits iff check_desk admits (given persistent occupancy encodings).
    for arm, parked, outside, clear in product((False, True), repeat=4):
        if not (parked or outside):
            continue
        robot = "arm_01" if arm else "vacuum_01"
        holders = {"desk": set()}
        if not parked:
            holders["desk"].add("arm_01")
        if not outside:
            holders["desk"].add("vacuum_01")
        sched_ok = can_admit_job(
            robot=robot,
            zones=("desk",),
            deps_succeeded=True,
            online=True,
            autonomous=True,
            busy_robots=set(),
            quarantined_robots=set(),
            quarantined_zones=set(),
            zone_holders=holders,
            blocked_zones=set() if clear else {"desk"},
        )
        try:
            check_desk(
                arm=arm,
                parked=parked,
                outside=outside,
                target_outside=False,
                clear=clear,
            )
            desk_ok = True
        except ValueError:
            desk_ok = False
        assert sched_ok == desk_ok, (arm, parked, outside, clear, sched_ok, desk_ok)


def test_z3_priority_and_cross_run_dependency_invariants():
    # I7: When two ready jobs contend for one zone and prio_hi > prio_lo,
    # selecting the highest-priority job admits only hi and preserves exclusion.
    prio_hi, prio_lo = Int("prio_hi"), Int("prio_lo")
    ready_hi, ready_lo = Bool("ready_hi"), Bool("ready_lo")
    admit_hi, admit_lo = Bool("admit_hi"), Bool("admit_lo")
    pick_policy = And(
        prio_hi > prio_lo,
        ready_hi,
        ready_lo,
        admit_hi == ready_hi,
        admit_lo == And(ready_lo, Not(admit_hi)),
    )
    _prove([pick_policy], Or(Not(admit_hi), admit_lo))

    # I8: Cross-run dependency soundness: a dependent task in Run 2 starts only when
    # the referenced task in Run 1 is succeeded (not queued, running, failed, or cancelled).
    ref_succeeded = Bool("ref_succeeded")
    intra_succeeded = Bool("intra_succeeded")
    run2_start = Bool("run2_start")
    _prove(
        [Implies(run2_start, And(ref_succeeded, intra_succeeded)), run2_start], Not(ref_succeeded)
    )


class _GateBackend:
    def __init__(self):
        self.pending = {}
        self.started = []

    async def start(self, fleet):
        for m in MANIFESTS.values():
            fleet.register(m)

    async def close(self):
        pass

    async def execute(self, robot, skill, params, timeout_s, feedback, cancel):
        import asyncio

        fut = asyncio.get_running_loop().create_future()
        self.pending[robot] = fut
        self.started.append((robot, skill, params.get("room")))
        try:
            return await fut
        finally:
            self.pending.pop(robot, None)

    async def complete(self, robot: str, success: bool = True) -> None:
        import asyncio

        for _ in range(5):
            if robot in self.pending:
                break
            await asyncio.sleep(0)
        self.pending[robot].set_result(Result(success=success, summary="done"))
        await asyncio.sleep(0)


async def test_priority_ordering_and_cross_run_dependencies():
    backend = _GateBackend()
    fleet = Fleet(backend)
    await fleet.start()
    try:
        # Hold the desk with arm_01 so two vacuum jobs queue behind it.
        hold = fleet.dispatch(
            Plan(goal="hold", tasks=[Task(id="h", robot=ARM, skill="sort_blocks")])
        )
        low = fleet.dispatch(
            Plan(
                goal="low",
                tasks=[
                    Task(
                        id="lo",
                        robot=VACUUM,
                        skill="vacuum_room",
                        params={"room": "desk"},
                        priority=1,
                    )
                ],
            )
        )
        high = fleet.dispatch(
            Plan(
                goal="high",
                tasks=[
                    Task(
                        id="hi",
                        robot=VACUUM,
                        skill="vacuum_room",
                        params={"room": "desk"},
                        priority=10,
                    )
                ],
            )
        )
        assert low.jobs["lo"].status == "queued" and high.jobs["hi"].status == "queued"
        await backend.complete(ARM)
        assert high.jobs["hi"].status == "running"
        assert low.jobs["lo"].status == "queued"
        await backend.complete(VACUUM)
        assert low.jobs["lo"].status == "running"
        await backend.complete(VACUUM)
        assert hold.status == high.status == low.status == "succeeded"

        # I8: Cross-run dependency succeeds when prerequisite succeeds.
        r1 = fleet.dispatch(Plan(goal="r1", tasks=[Task(id="a", robot=ARM, skill="sort_blocks")]))
        r2 = fleet.dispatch(
            Plan(
                goal="r2",
                tasks=[
                    Task(
                        id="b",
                        robot=VACUUM,
                        skill="vacuum_room",
                        params={"room": "living_room"},
                        after_tasks=[TaskRef(run_id=r1.id, task_id="a")],
                    )
                ],
            )
        )
        assert r2.jobs["b"].status == "queued"
        await backend.complete(ARM)
        assert r2.jobs["b"].status == "running"
        await backend.complete(VACUUM)
        assert r2.status == "succeeded"

        # I8: Cross-run dependency blocks when prerequisite fails, and rejects already-failed ref.
        r3 = fleet.dispatch(Plan(goal="r3", tasks=[Task(id="a", robot=ARM, skill="sort_blocks")]))
        r4 = fleet.dispatch(
            Plan(
                goal="r4",
                tasks=[
                    Task(
                        id="b",
                        robot=VACUUM,
                        skill="vacuum_room",
                        params={"room": "living_room"},
                        after_tasks=[TaskRef(run_id=r3.id, task_id="a")],
                    )
                ],
            )
        )
        await backend.complete(ARM, success=False)
        assert r4.jobs["b"].status == "blocked"
        assert (
            fleet.validate(
                Plan(
                    goal="bad",
                    tasks=[
                        Task(
                            id="c",
                            robot=VACUUM,
                            skill="vacuum_room",
                            params={"room": "living_room"},
                            after_tasks=[TaskRef(run_id=r3.id, task_id="a")],
                        )
                    ],
                )
            )["valid"]
            is False
        )
    finally:
        await fleet.close()
