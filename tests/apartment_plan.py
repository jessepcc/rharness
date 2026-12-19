"""Fixed apartment mission used as test data. The harness itself never plans."""

from pathlib import Path

from rharness.contracts import Plan

DEMO = Plan.model_validate_json(
    (Path(__file__).parent / "fixtures/apartment_plan.json").read_text()
)
