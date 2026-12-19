"""Shared, strict motion schema for both RoboDojo planning modes."""

from collections.abc import Iterable
from typing import Any, Literal

from pydantic import BaseModel, Field


class Step(BaseModel, extra="forbid", strict=True):
    op: Literal["tap", "pick", "place", "home"]
    arm: Literal["left", "right"]
    u: int | None = Field(None, ge=0, le=639)
    v: int | None = Field(None, ge=0, le=479)
    z_mm: int | None = Field(None, ge=0, le=300)
    yaw_deg: int = Field(0, ge=-180, le=180)
    repeat: int = Field(1, ge=1, le=12)


def validate(steps: list[Step], holding: Iterable[str] = ()) -> list[dict[str, Any]]:
    plan: list[dict[str, Any]] = []
    held = set(holding)
    for step in steps:
        if step.op != "tap" and step.repeat != 1:
            raise ValueError("Only tap may repeat")
        if step.op == "home":
            held.discard(step.arm)
            plan.append({"op": step.op, "arm": step.arm})
            continue
        if None in (step.u, step.v, step.z_mm):
            raise ValueError("tap, pick and place require u, v and z_mm")
        if step.op == "place":
            if step.arm not in held:
                raise ValueError("place requires a preceding pick with the same arm")
            held.remove(step.arm)
        elif step.arm in held:
            raise ValueError("tap and pick require an empty gripper")
        elif step.op == "pick":
            held.add(step.arm)
        plan.append(step.model_dump(exclude=set() if step.op == "tap" else {"repeat"}))
    return plan
