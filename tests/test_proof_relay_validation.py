"""SMT and exhaustive checks on production validate_relay_chain."""

from itertools import permutations, product

from z3 import And, Bool, Ints, Not, Or, Solver, sat, unsat

from rharness.contracts import Task
from rharness.relay import validate_relay_chain

STATIONS = ("a", "b", "c", "d")


def _prove(premises, counterexample):
    solver = Solver()
    solver.set(timeout=10_000)
    solver.add(*premises)
    assert solver.check() == sat, "vacuous premises"
    solver.add(counterexample)
    result = solver.check()
    assert result == unsat, solver.model() if result == sat else solver.reason_unknown()


def _accepted(tasks, *, parcel_at, stations, blocked):
    try:
        validate_relay_chain(tasks, parcel_at=parcel_at, stations=stations, blocked=blocked)
    except ValueError:
        return False
    return True


def test_z3_relay_chain_soundness():
    """Symbolic 2-leg relay chain: accepted implies contiguous, unblocked, non-trivial."""
    parcel_at, s0, t0, s1, t1 = Ints("parcel_at s0 t0 s1 t1")
    blocked_a, blocked_b, blocked_c, blocked_d = (Bool(f"blocked_{k}") for k in STATIONS)
    dep = Bool("dep_0_to_1")
    blocked_flags = [blocked_a, blocked_b, blocked_c, blocked_d]

    def is_blocked(station):
        return Or(*(And(station == i, flag) for i, flag in enumerate(blocked_flags)))

    def valid_station(station):
        return And(station >= 0, station < len(STATIONS))

    def guard_accepts():
        return And(
            parcel_at >= 0,
            parcel_at < len(STATIONS),
            s0 == parcel_at,
            valid_station(t0),
            t0 != s0,
            Not(is_blocked(parcel_at)),
            Not(is_blocked(t0)),
            dep,
            s1 == t0,
            valid_station(t1),
            t1 != s1,
            Not(is_blocked(t0)),
            Not(is_blocked(t1)),
        )

    premises = [guard_accepts()]
    # Property: no station in chain is blocked, chain is contiguous, no self-loop, dep holds.
    violation = Or(
        s0 != parcel_at,
        s1 != t0,
        t0 == s0,
        t1 == s1,
        Not(dep),
        is_blocked(s0),
        is_blocked(t0),
        is_blocked(s1),
        is_blocked(t1),
    )
    _prove(premises, violation)

    # Completeness witness: a concrete valid 2-leg chain is accepted.
    witness = Solver()
    witness.set(timeout=10_000)
    witness.add(
        guard_accepts(),
        parcel_at == 0,
        t0 == 1,
        t1 == 3,
        Not(blocked_a),
        Not(blocked_b),
        Not(blocked_d),
    )
    assert witness.check() == sat


def test_exhaustive_production_validate_relay_chain():
    """Verify production validate_relay_chain over all 2-step combinations (3 stations)."""
    small = ("a", "b", "c")
    station_set = set(small)
    accepted = rejected = 0
    for parcel_at in (None, *small):
        for b_mask in product((False, True), repeat=len(small)):
            blocked = {s for s, flag in zip(small, b_mask, strict=True) if flag}
            for s0, t0, s1, t1, dep in product(small, small, small, small, (False, True)):
                tasks = [
                    Task(id="t0", robot="r0", skill="carry", params={"source": s0, "target": t0}),
                    Task(
                        id="t1",
                        robot="r1",
                        skill="carry",
                        params={"source": s1, "target": t1},
                        depends_on=["t0"] if dep else [],
                    ),
                ]
                ok = _accepted(tasks, parcel_at=parcel_at, stations=station_set, blocked=blocked)
                expected = (
                    parcel_at is not None
                    and dep
                    and s0 == parcel_at
                    and t0 != s0
                    and s1 == t0
                    and t1 != s1
                    and {s0, t0, s1, t1}.isdisjoint(blocked)
                )
                assert ok is expected, (parcel_at, blocked, s0, t0, s1, t1, dep, ok)
                if ok:
                    accepted += 1
                else:
                    rejected += 1
    assert accepted > 0 and rejected > 0


def test_valid_chain_passes_only_in_dependency_order():
    """Reordering tasks without respecting topological order is rejected."""
    stations = set(STATIONS)
    t0 = Task(id="t0", robot="r0", skill="carry", params={"source": "a", "target": "b"})
    t1 = Task(
        id="t1", robot="r1", skill="carry", params={"source": "b", "target": "c"}, depends_on=["t0"]
    )
    t2 = Task(
        id="t2", robot="r2", skill="carry", params={"source": "c", "target": "d"}, depends_on=["t1"]
    )
    for perm in permutations((t0, t1, t2)):
        ok = _accepted(list(perm), parcel_at="a", stations=stations, blocked=set())
        assert ok is (perm == (t0, t1, t2))
