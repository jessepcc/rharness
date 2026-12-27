"""A site: everything about a place that is not a robot.

The simulator generates one. For real equipment, write the same structure as JSON and pass it
with ``--site``. The harness reads it; only the agent interprets it.
"""

from __future__ import annotations

from typing import Self

from pydantic import Field, model_validator

from .contracts import Contract, Entity, Name
from .sensors import SensorSource

# A tripped interlock reopens only once readings fall clearly below its limit.
REOPEN = 0.8


class Zone(Contract):
    """An exclusive area. ``rect`` is ``[x_min, y_min, x_max, y_max]`` in world metres."""

    id: Name
    label: str = Field(min_length=1, max_length=128)
    rect: list[float] | None = Field(default=None, min_length=4, max_length=4)


class Interlock(Contract):
    """A condition for entering a zone, enforced on every robot without the exempt rating.

    Entry needs at least one fresh reading, and every sensor's last reading below ``below``.
    No evidence means no entry. A high reading keeps the zone shut even after it expires, until
    the same sensor reads low again. Interlocks gate entry. A robot already inside must protect
    itself, because that has to work without a network.
    """

    zone: Name
    sensors: list[Name] = Field(min_length=1, max_length=16)
    below: float
    exempt: Name | None = None

    def reopen_below(self) -> float:
        """Threshold a tripped interlock must fall below to reopen."""
        if self.below > 0:
            return self.below * REOPEN
        if self.below < 0:
            return self.below * (2 - REOPEN)
        return 0.0


class Document(Contract):
    """Site paperwork an agent should read, such as drawings, permits and logs."""

    id: Name
    title: str = Field(min_length=1, max_length=128)
    text: str = Field(min_length=1, max_length=16384)


class Site(Contract):
    name: str = Field(min_length=1, max_length=128)
    goal: str = Field(default="", max_length=2048)
    zones: list[Zone] = Field(default_factory=list, max_length=256)
    sensors: list[SensorSource] = Field(default_factory=list, max_length=128)
    interlocks: list[Interlock] = Field(default_factory=list, max_length=256)
    documents: list[Document] = Field(default_factory=list, max_length=32)
    entities: list[Entity] = Field(default_factory=list, max_length=256)

    @model_validator(mode="after")
    def references(self) -> Self:
        for kind, ids in (
            ("zone", [z.id for z in self.zones]),
            ("sensor", [s.id for s in self.sensors]),
            ("document", [d.id for d in self.documents]),
            ("interlock", [lock.zone for lock in self.interlocks]),
        ):
            if len(set(ids)) != len(ids):
                raise ValueError(f"duplicate {kind} ID")
        scalars = {s.id for s in self.sensors if s.kind == "scalar"}
        for interlock in self.interlocks:
            if missing := set(interlock.sensors) - scalars:
                raise ValueError(f"interlock on {interlock.zone} needs scalar sensors: {missing}")
        return self
