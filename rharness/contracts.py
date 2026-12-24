"""Data crossing the agent, scheduler and robot boundaries."""

from __future__ import annotations

import asyncio
import json
from collections.abc import Callable
from graphlib import CycleError, TopologicalSorter
from typing import TYPE_CHECKING, Annotated, Literal, Protocol, Self

from jsonschema import Draft202012Validator
from jsonschema.exceptions import SchemaError
from pydantic import BaseModel, ConfigDict, Field, JsonValue, model_validator

if TYPE_CHECKING:
    from .fleet import Fleet

Name = Annotated[str, Field(pattern=r"^[a-zA-Z][a-zA-Z0-9_]{0,62}$")]
Mode = Literal["autonomous", "teleop"]
Feedback = Callable[[float, str], None]


class Contract(BaseModel):
    model_config = ConfigDict(extra="forbid", allow_inf_nan=False, strict=True)


class Skill(Contract):
    name: Name
    description: str = Field(min_length=1, max_length=4096)
    params_schema: dict[str, JsonValue]
    zones: list[Name] = Field(default_factory=list)
    zone_param: Name | None = None
    nominal_duration_s: float | None = Field(default=None, gt=0, le=3600.0)

    @model_validator(mode="after")
    def check(self) -> Self:
        schema = self.params_schema
        # A published schema must never cause a network or filesystem lookup.
        if '"$ref"' in json.dumps(schema) or '"$dynamicRef"' in json.dumps(schema):
            raise ValueError("skill schemas must be self-contained, without references")
        try:
            Draft202012Validator.check_schema(schema)
        except SchemaError as exc:
            raise ValueError(exc.message) from exc
        if schema.get("type") != "object" or schema.get("additionalProperties") is not False:
            raise ValueError("use a closed object schema for skill parameters")
        if self.zone_param:
            prop = schema.get("properties", {}).get(self.zone_param, {})
            if (
                not isinstance(prop, dict)
                or not prop.get("enum")
                or self.zone_param not in schema.get("required", [])
            ):
                raise ValueError("zone_param must identify a required, enumerated property")
            for zone in prop["enum"]:
                if not isinstance(zone, str) or not zone.isidentifier() or not zone.isascii():
                    raise ValueError("invalid zone name")
        return self

    def possible_zones(self) -> set[str]:
        zones = set(self.zones)
        if self.zone_param:
            zones.update(self.params_schema["properties"][self.zone_param]["enum"])
        return zones

    def resolve(self, params: dict) -> tuple[str, ...]:
        json.dumps(params, allow_nan=False)
        error = next(Draft202012Validator(self.params_schema).iter_errors(params), None)
        if error:
            raise ValueError(f"{self.name}: {error.message}")
        zones = set(self.zones)
        if self.zone_param:
            zones.add(params[self.zone_param])
        return tuple(sorted(zones))


class Manifest(Contract):
    """What one robot is and can do. Publishing it is all it takes to join the fleet."""

    id: Name
    policy: str = Field(min_length=1, max_length=128)
    mode: Mode = "autonomous"
    hardware: str = Field(min_length=1, max_length=128)
    skills: list[Skill] = Field(max_length=64)
    cameras: list[Name] = Field(default_factory=list, max_length=16)
    # Certifications that exempt the robot from matching site interlocks, such as "ex".
    ratings: list[Name] = Field(default_factory=list, max_length=16)

    @model_validator(mode="after")
    def unique_names(self) -> Self:
        if len({s.name for s in self.skills}) != len(self.skills):
            raise ValueError("duplicate skill")
        if len(set(self.cameras)) != len(self.cameras):
            raise ValueError("duplicate camera")
        return self

    def skill(self, name: str) -> Skill:
        for skill in self.skills:
            if skill.name == name:
                return skill
        raise ValueError(f"{self.id} does not offer {name}")


class Entity(Contract):
    """An object in the shared world that an agent may plan around."""

    id: Name
    kind: Name
    label: str = Field(min_length=1, max_length=128)
    zone: Name | None = None
    pose: list[float] = Field(default_factory=list, max_length=6)
    held_by: Name | None = None
    attributes: dict[str, JsonValue] = Field(default_factory=dict)


class TaskRef(Contract):
    """Reference to a task in an existing run for cross-run dependencies."""

    run_id: str = Field(min_length=1, max_length=64, pattern=r"^[a-zA-Z0-9_-]{1,64}$")
    task_id: Name


class Check(Contract):
    """An outcome the harness measures for itself, whatever the robot reports.

    Name either a scalar ``sensor`` or an ``entity`` with one of its ``attribute`` names. The
    condition must become true within ``within_s`` and stay true for ``hold_s``. A stale or
    missing sensor never satisfies a check.
    """

    sensor: Name | None = None
    entity: Name | None = None
    attribute: Name | None = None
    op: Literal["<", "<=", "==", "!=", ">=", ">"]
    value: float | int | bool | str
    within_s: float = Field(default=30.0, gt=0, le=600)
    hold_s: float = Field(default=0.0, ge=0, le=120)

    @model_validator(mode="after")
    def one_subject(self) -> Self:
        if (self.sensor is None) == (self.entity is None):
            raise ValueError("a check names either a sensor or an entity")
        if (self.entity is None) != (self.attribute is None):
            raise ValueError("an entity check needs an attribute")
        if self.op in ("<", "<=", ">=", ">") and (
            isinstance(self.value, bool) or not isinstance(self.value, (int, float))
        ):
            raise ValueError("an ordered comparison needs a number")
        if self.hold_s >= self.within_s:
            raise ValueError("hold_s must be shorter than within_s")
        return self

    def __str__(self) -> str:
        subject = self.sensor or f"{self.entity}.{self.attribute}"
        return f"{subject} {self.op} {self.value}"

    def passes(self, measured: JsonValue) -> bool:
        if self.op in ("==", "!="):
            return (measured == self.value) == (self.op == "==")
        if isinstance(measured, bool) or not isinstance(measured, (int, float)):
            return False
        return {
            "<": measured < self.value,
            "<=": measured <= self.value,
            ">=": measured >= self.value,
            ">": measured > self.value,
        }[self.op]


class Task(Contract):
    id: Name
    robot: Name
    skill: Name
    params: dict[str, JsonValue] = Field(default_factory=dict)
    timeout_s: float = Field(default=120.0, gt=0, le=3600.0)
    depends_on: list[Name] = Field(default_factory=list, max_length=64)
    priority: int = Field(default=0, ge=-100, le=100)
    after_tasks: list[TaskRef] = Field(default_factory=list, max_length=16)
    expect: list[Check] = Field(default_factory=list, max_length=8)


class Plan(Contract):
    goal: str = Field(min_length=1, max_length=512)
    tasks: list[Task] = Field(min_length=1, max_length=64)

    @model_validator(mode="after")
    def check_dag(self) -> Self:
        graph = {t.id: t.depends_on for t in self.tasks}
        if len(graph) != len(self.tasks):
            raise ValueError("duplicate task ID")
        for deps in graph.values():
            if set(deps) - graph.keys():
                raise ValueError("unknown dependency")
            if len(set(deps)) != len(deps):
                raise ValueError("duplicate dependency")
        try:
            TopologicalSorter(graph).prepare()
        except CycleError as exc:
            raise ValueError("cyclic dependencies") from exc
        return self


class Result(Contract):
    """What a robot reports. ``data`` and ``image`` are its evidence for the agent."""

    success: bool
    summary: str
    image_uri: str | None = None
    data: dict[str, JsonValue] = Field(default_factory=dict)
    image: bytes | None = Field(default=None, repr=False)


class StopUnconfirmed(RuntimeError):
    """A remote operation may still be moving. Keep its resources reserved."""


class Backend(Protocol):
    """A source of robots: a simulator, a ROS graph or your own driver.

    Optional methods: ``validate_plan(tasks)`` to reject plans its robots cannot do,
    ``capture(robot, camera)`` for on-demand images, ``telemetry()`` for console-only data and
    ``install_routes(app, fleet, controls)`` for operator endpoints.
    """

    async def start(self, fleet: Fleet) -> None: ...
    async def close(self) -> None: ...
    async def execute(
        self,
        robot: str,
        skill: str,
        params: dict,
        timeout_s: float,
        feedback: Feedback,
        cancel: asyncio.Event,
    ) -> Result:
        """Return only on a terminal result. Raise StopUnconfirmed for an ambiguous stop."""
        ...
