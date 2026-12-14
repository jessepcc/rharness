"""Optional regression fixture for the apartment simulator and ROS bridge."""

from pathlib import Path

from .contracts import Plan

DEMO = Plan.model_validate_json((Path(__file__).parent / "assets/apartment_plan.json").read_text())
