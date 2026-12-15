"""SMT checks on the production interpolation, in exact real arithmetic."""

from z3 import Or, Reals, Solver, sat, unsat

from rharness.interactive import DESK_X, MAX_STEPS
from rharness.interactive_scene import waypoint


def prove(premises, counterexample):
    solver = Solver()
    solver.set(timeout=10_000)
    solver.add(*premises)
    assert solver.check() == sat  # Exclude inconsistent assumptions.
    solver.add(counterexample)
    result = solver.check()
    assert result == unsat, solver.model() if result == sat else solver.reason_unknown()


def test_no_desk_crossing_or_overshoot_on_interruption():
    start, target, k, n = Reals("start target k n")
    position = waypoint(start, target, k, n)
    prefix = [n >= 1, k >= 0, k <= n, k <= MAX_STEPS]
    prove([*prefix, start <= DESK_X, target <= DESK_X], position > DESK_X)
    prove([*prefix, start > DESK_X, target > DESK_X], position <= DESK_X)
    prove(prefix, (position - start) * (position - target) > 0)
    prove([*prefix, k == n], position != target)


def test_per_tick_and_per_call_displacement():
    x, y, tx, ty, k, n, speed = Reals("x y tx ty k n speed")
    # n = max(1, ceil(distance / speed)) implies this weaker condition.
    budget = [n >= 1, speed > 0, (tx - x) ** 2 + (ty - y) ** 2 <= (n * speed) ** 2]
    prefix = [*budget, k >= 1, k <= n, k <= MAX_STEPS]
    px = waypoint(x, tx, k, n)
    py = waypoint(y, ty, k, n)
    dx = px - waypoint(x, tx, k - 1, n)
    dy = py - waypoint(y, ty, k - 1, n)
    prove(
        prefix,
        Or(
            dx**2 + dy**2 > speed**2,
            (px - x) ** 2 + (py - y) ** 2 > (MAX_STEPS * speed) ** 2,
        ),
    )
