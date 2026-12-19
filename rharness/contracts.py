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
    zones: list[Name]
    zone_param: Name | None = None
    effect: Literal["relocate", "sort", "clean", "move", "grasp"] | None = None
    nominal_duration_s: float | None = Field(default=None, gt=0, le=3600.0)
    preconditions: list[str] = Field(default_factory=list, max_length=16)
    postconditions: list[str] = Field(default_factory=list, max_length=16)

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
    id: Name
    policy: str = Field(min_length=1, max_length=128)
    mode: Mode = "autonomous"
    hardware: str = Field(min_length=1, max_length=128)
    skills: list[Skill] = Field(max_length=64)
    cameras: list[Name] = Field(default_factory=list, max_length=16)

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


class Task(Contract):
    id: Name
    robot: Name
    skill: Name
    params: dict[str, JsonValue] = Field(default_factory=dict)
    timeout_s: float = Field(default=60.0, gt=0, le=3600.0)
    depends_on: list[Name] = Field(default_factory=list, max_length=64)
    priority: int = Field(default=0, ge=-100, le=100)
    after_tasks: list[TaskRef] = Field(default_factory=list, max_length=16)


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
    success: bool
    summary: str
    image_uri: str | None = None


class StopUnconfirmed(RuntimeError):
    """A remote operation may still be moving. Keep its resources reserved."""


class Backend(Protocol):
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
