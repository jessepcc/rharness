"""Single-event-loop blackboard. Camera bytes and agent wakes have separate channels."""

from __future__ import annotations

import asyncio
import math
from collections import deque
from collections.abc import Iterable
from dataclasses import dataclass, field
from datetime import UTC, datetime
from time import monotonic

from .contracts import Entity, Manifest


@dataclass
class Robot:
    manifest: Manifest
    last_seen: float = field(default_factory=monotonic)
    online: bool = True
    pose: list[float] = field(default_factory=list)
    joints: dict[str, float] = field(default_factory=dict)
    frames: dict[str, bytes] = field(default_factory=dict)
    occupied_zones: frozenset[str] = frozenset()

    def view(self) -> dict:
        return {
            **self.manifest.model_dump(),
            "online": self.online,
            "pose": self.pose,
            "joints": self.joints,
            "occupied_zones": sorted(self.occupied_zones),
        }


def _values(entity: Entity) -> dict[tuple[str, ...], object]:
    """An entity's values by path, with each attribute on its own."""
    fields = entity.model_dump(exclude={"id", "attributes"})
    return {(name,): value for name, value in fields.items()} | {
        ("attributes", name): value for name, value in entity.attributes.items()
    }


class Board:
    def __init__(self) -> None:
        self.robots: dict[str, Robot] = {}
        self.events: deque[dict] = deque(maxlen=150)
        # Display counter: any change, including motion telemetry, progress and tool logs.
        self.revision = 0
        # Planning counter for expected_revision: robots, entities, zones, runs and safety
        # state only, so an agent's own reads and a robot's motion do not make it stale.
        self.world_revision = 0
        self.seq = 0
        self.cursor = 0
        self.tool_calls = 0
        self._entity_groups: dict[str, dict[str, Entity]] = {}
        # Which values of each entity have ever changed. Names, not old values: a valve that
        # was closed and opened again must still be reported, or an agent keeps the wrong state.
        self._entity_changes: dict[str, set[tuple[str, ...]]] = {}
        self._entities_read = False  # An agent has asked for the world.
        self._updates = asyncio.Event()
        self._wakes = asyncio.Event()

    def changed(self, *, world: bool = False) -> None:
        if world:
            self.world_revision += 1
        self.revision += 1
        self._updates.set()
        self._updates = asyncio.Event()

    async def wait_for_update(self, revision: int) -> None:
        if self.revision == revision:
            await self._updates.wait()

    def emit(self, kind: str, message: str, *, wake: bool = False) -> None:
        self.seq += 1
        self.events.append(
            {
                "seq": self.seq,
                "at": datetime.now(UTC).isoformat(),
                "kind": kind,
                "message": message[:1024],
                "wake": wake,
            }
        )
        if wake:
            self.cursor = self.seq
            self._wakes.set()
            self._wakes = asyncio.Event()
        self.tool_calls += kind == "tool"
        # A tool-call log entry records an agent's request; it does not change the world.
        self.changed(world=kind != "tool")

    def change(self, message: str) -> None:
        self.emit("scene", message, wake=True)

    async def wait_for_event(self, after: int, timeout_s: float) -> dict:
        if not 0 <= after <= self.cursor or not 0 < timeout_s <= 120:
            raise ValueError("invalid cursor or timeout")
        if self.cursor <= after:
            try:
                async with asyncio.timeout(timeout_s):
                    await self._wakes.wait()
            except TimeoutError:
                pass
        return {
            "cursor": self.cursor,
            "events": [e for e in self.events if e["wake"] and e["seq"] > after],
        }

    def register(self, manifest: Manifest) -> None:
        robot = self.robots.get(manifest.id)
        if robot is None:
            self.robots[manifest.id] = Robot(manifest)
        else:
            robot.last_seen = monotonic()
            if robot.online and robot.manifest == manifest:
                return
            robot.online = True
            robot.manifest = manifest
            robot.frames = {k: v for k, v in robot.frames.items() if k in manifest.cameras}
        self.emit("robot", f"{manifest.id} online · {manifest.policy} ({manifest.mode})", wake=True)

    @property
    def entities(self) -> dict[str, Entity]:
        return {k: e for group in self._entity_groups.values() for k, e in group.items()}

    def set_entities(
        self, entities: Iterable[Entity], *, namespace: str = "default", baseline: bool = False
    ) -> None:
        group = {e.id: e for e in (Entity.model_validate(e.model_dump()) for e in entities)}
        before = self._entity_groups.get(namespace)
        if baseline:
            for key in (before or {}).keys() | group.keys():
                self._entity_changes.pop(key, None)
            self._entity_groups[namespace] = group
            if before != group:
                self.changed(world=True)
            return
        if before != group:
            if before:
                self._note_changes(before, group)
            self._entity_groups[namespace] = group
            self.changed(world=True)
            if group and not before and self._entities_read:
                # Too many to repeat in every update, and the agent's picture lacks them.
                self.emit(
                    "scene",
                    f"New entities, call get_world_state · {', '.join(group)}",
                    wake=True,
                )

    def _note_changes(self, before: dict[str, Entity], after: dict[str, Entity]) -> None:
        for key in before.keys() | after.keys():
            old = _values(before[key]) if key in before else {}
            new = _values(after[key]) if key in after else {}
            paths = {p for p in old.keys() | new.keys() if old.get(p, ...) != new.get(p, ...)}
            if paths:
                self._entity_changes.setdefault(key, set()).update(paths)

    def entity_changes(self) -> list[dict]:
        """Current values of whatever has changed since the entities were first listed."""
        entities = self.entities
        changes: list[dict] = []
        for key, paths in sorted(self._entity_changes.items()):
            if key not in entities:
                changes.append({"id": key, "removed": True})
                continue
            values, change = _values(entities[key]), {"id": key}
            for path in sorted(paths):
                target = change.setdefault("attributes", {}) if len(path) == 2 else change
                target[path[-1]] = values.get(path)
            changes.append(change)
        return changes

    def observe(
        self,
        robot: str,
        *,
        pose: list[float] | None = None,
        joints: dict[str, float] | None = None,
        occupied_zones: Iterable[str] | None = None,
    ) -> None:
        r = self.robots.get(robot)
        if not r:
            return
        dirty = world = False
        if pose is not None and pose != r.pose and len(pose) == 3 and all(map(math.isfinite, pose)):
            r.pose = list(pose)
            dirty = True
        if joints is not None and joints != r.joints and all(map(math.isfinite, joints.values())):
            r.joints = dict(joints)
            dirty = True
        if occupied_zones is not None:
            zones = frozenset(occupied_zones)
            if not all(z.isidentifier() and z.isascii() for z in zones):
                return
            if zones != r.occupied_zones:
                r.occupied_zones = zones
                dirty = world = True
        if dirty:
            # Pose and joint telemetry refresh displays; only occupancy affects admission.
            self.changed(world=world)

    def frame(self, robot: str, camera: str, jpeg: bytes) -> None:
        r = self.robots.get(robot)
        if r and camera in r.manifest.cameras:
            r.frames[camera] = jpeg

    def snapshot(self, robot: str, camera: str) -> bytes:
        r = self.robots.get(robot)
        if not r or not r.online or camera not in r.frames:
            raise ValueError("camera unavailable")
        return r.frames[camera]
