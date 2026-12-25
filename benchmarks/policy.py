"""A scripted reference mission over plain MCP, using only what any agent can see.

It proves that every incident can be solved and doubles as an end-to-end test. It is not a
planner inside the harness: it is one more external client. ``evidence_rules`` also asks which
section each partial set of evidence would blame, using one simple rule per set.
"""

from __future__ import annotations

import re
from dataclasses import dataclass, field
from itertools import cycle

from rharness.client import RobotClient


@dataclass
class Briefing:
    """What the paperwork and drawing say."""

    open_point: int
    vent: str
    reach: dict[int, list[str]]
    sections = range(1, 7)

    @classmethod
    def read(cls, site: dict, world: dict) -> Briefing:
        text = {d["id"]: d["text"] for d in site["documents"]}
        moved = re.search(r"open point is now V(\d)", text["shift_log"])
        normal = re.search(r"V(\d) closed as the open point", text["drawing"])
        return cls(
            open_point=int((moved or normal)[1]),
            vent=re.search(r"bay_\d", text["permits"])[0],
            reach={
                int(e["id"][1:]): e["attributes"]["reach_from"]
                for e in world["entities"]
                if e["kind"] == "valve"
            },
        )

    def leg(self, section: int) -> range:
        """Sections fed from the same side of the header."""
        return range(1, self.open_point) if section < self.open_point else range(self.open_point, 7)

    def leaking_leg(self, sensors: dict) -> range:
        """The leg whose supply exceeds what its consumers take."""
        legs = {"flow_north": self.leg(1), "flow_south": self.leg(6)}
        excess = {
            meter: sensors[meter] - sum(sensors[f"flow_{s}"] for s in leg)
            for meter, leg in legs.items()
        }
        return legs[max(excess, key=excess.get)]


@dataclass
class Crew:
    """Dispatch plans, sleep on events and send a scout when an interlock holds a task."""

    client: RobotClient
    robots: dict[str, list[str]] = field(default_factory=dict)
    results: dict[str, dict] = field(default_factory=dict)

    async def muster(self) -> None:
        listed = await self.client.call("list_robots")
        for robot in listed["result"]:
            for skill in robot["skills"]:
                self.robots.setdefault(skill["name"], []).append(robot["id"])

    async def world(self) -> dict:
        return await self.client.call("get_world_state")

    async def run(self, goal: str, tasks: list[dict]) -> dict[str, str]:
        sent = await self.client.call("dispatch_plan", plan={"goal": goal, "tasks": tasks})
        run_id, cursor = sent["run_id"], sent["cursor"]
        retests: dict[str, str] = {}
        while True:
            update = await self.client.call("wait_for_event", after=cursor, timeout_s=20)
            cursor, world = update["cursor"], update["world"]
            runs = {run["id"]: run for run in world["runs"]}
            mission = runs[run_id]
            if mission["status"] != "running":
                break
            held = {
                match[1]
                for task in mission["tasks"].values()
                if task["status"] == "queued"
                and (match := re.match(r"Waiting for (\w+) entry", task["message"]))
            }
            for bay in held:
                last = runs.get(retests.get(bay, ""))
                if bay.startswith("bay") and (last is None or last["status"] != "running"):
                    retests[bay] = await self._retest(bay)
        for task_id, task in mission["tasks"].items():
            if task["status"] == "succeeded":
                evidence = await self.client.call("get_task_result", run_id=run_id, task_id=task_id)
                self.results[task_id] = evidence["data"]
        return {
            key: task["message"]
            for key, task in mission["tasks"].items()
            if task["status"] != "succeeded"
        }

    async def _retest(self, bay: str) -> str:
        sent = await self.client.call(
            "dispatch_skill",
            robot=self.robots["inspect_bay"][0],
            skill="inspect_bay",
            params={"bay": bay},
        )
        return sent["run_id"]


def _bay_at(x: float, north: bool) -> int:
    column = min(max(int((x + 2.5) // 5), 0), 2)
    return column + 1 if north else 6 - column


def _column(section: int) -> int:
    return section - 1 if section <= 3 else 6 - section


def locate(briefing: Briefing, sensors: dict, findings: dict[int, dict]) -> int:
    """On the leaking leg, follow the gas upwind to where it first appears along the pipe."""
    leg = [s for s in briefing.leaking_leg(sensors) if f"bay_{s}" != briefing.vent]
    loudest = max((s for s in leg if s in findings), key=lambda s: findings[s]["max_lel_pct"])
    north = loudest <= 3
    levels = {
        point["x"]: point["lel_pct"]
        for s in leg
        if s in findings and (s <= 3) == north
        for point in findings[s]["profile"]
    }
    east = not 90 < sensors["wind_toward"] < 270
    threshold = 0.4 * max(levels.values())
    first = next(x for x in sorted(levels, reverse=not east) if levels[x] >= threshold)
    return _bay_at(first + (-0.6 if east else 0.6), north)


def evidence_rules(briefing: Briefing, sensors: dict, findings: dict[int, dict]) -> dict[str, int]:
    """Which section would each set of evidence blame?"""
    fixed = {
        s: sensors[f"gas_{s}"] if isinstance(sensors[f"gas_{s}"], float) else -1.0
        for s in briefing.leaking_leg(sensors)
        if f"bay_{s}" != briefing.vent
    }
    return {
        # Robots pooling their own measurements: blame the strongest gas they found.
        "robots_only": max(findings, key=lambda s: findings[s]["max_lel_pct"]),
        # Control room without robots: right leg, right paperwork, strongest detector.
        "instruments_only": max(fixed, key=fixed.get),
        "whole_picture": locate(briefing, sensors, findings),
    }


async def survey(crew: Crew, sections) -> dict[int, dict]:
    """Every scout and drone in parallel. Each bay has one owner, so nobody queues for long."""
    scouts = cycle(crew.robots["inspect_bay"])
    tasks = [
        {
            "id": f"inspect_{s}",
            "robot": next(scouts),
            "skill": "inspect_bay",
            "params": {"bay": f"bay_{s}"},
        }
        for s in sections
    ]
    missed = await crew.run("Measure gas along the pipework", tasks)
    if missed:
        await crew.run("Repeat missed bays", [t for t in tasks if t["id"] in missed])
    return {s: crew.results[f"inspect_{s}"] for s in sections if f"inspect_{s}" in crew.results}


def isolation_plan(briefing: Briefing, leak: int, world: dict, robot: str) -> list[dict]:
    """Cut the supply from clean air first, then seal the far side, then restore the rest."""
    # The bay just downwind may read clean one moment and fill with gas the next.
    column = _column(leak) + (-1 if 90 < world["sensors"]["wind_toward"] < 270 else 1)
    gassy = {*world["entry_denied"], f"bay_{leak}"}
    gassy |= {f"bay_{s}" for s in range(1, 7) if _column(s) == column and (s <= 3) == (leak <= 3)}
    north = leak < briefing.open_point
    near, far = (leak, leak + 1) if north else (leak + 1, leak)
    upstream = range(near, 0, -1) if north else range(near, 8)
    leak_bay = f"bay_{leak}"

    def stance(valve: int) -> str:
        options = briefing.reach[valve]
        return min(options, key=lambda bay: (bay == leak_bay, bay in gassy, bay == briefing.vent))

    first = next((v for v in upstream if stance(v) not in gassy), near)
    tasks: list[dict] = []

    def turn(key: str, valve: int, position: str, after: list[str], checks=()) -> None:
        tasks.append(
            {
                "id": key,
                "robot": robot,
                "skill": "operate_valve",
                "params": {"valve": f"V{valve}", "position": position, "bay": stance(valve)},
                "depends_on": after,
                "timeout_s": 240,
                "expect": [
                    {
                        "entity": f"V{valve}",
                        "attribute": "position",
                        "op": "==",
                        "value": position,
                    },
                    *checks,
                ],
            }
        )

    def in_service(section: int) -> dict:
        return {"sensor": f"pressure_{section}", "op": ">=", "value": 3.0, "within_s": 60}

    cut = {"sensor": f"pressure_{leak}", "op": "<", "value": 1.0, "within_s": 60}
    turn("cut_supply", first, "closed", [], [cut])
    sealed = ["cut_supply"]
    if first != near:
        turn("close_near", near, "closed", sealed)
        sealed = ["close_near"]
    if far != briefing.open_point:
        turn("close_far", far, "closed", sealed)
        sealed = ["close_far"]
        beyond = range(far, briefing.open_point) if north else range(briefing.open_point, far)
        turn(
            "restore_far_side", briefing.open_point, "open", sealed, [in_service(s) for s in beyond]
        )
    if first != near:
        between = range(first, near) if north else range(near, first)
        turn("restore_near_side", first, "open", sealed, [in_service(s) for s in between])
    return tasks


async def solve(client: RobotClient, *, sweep_all: bool = False) -> dict:
    """Run the whole mission. ``sweep_all`` also collects evidence the leg balance rules out."""
    crew = Crew(client)
    site = await client.call("describe_site")
    await crew.muster()
    world = await crew.world()
    briefing = Briefing.read(site, world)
    leg = briefing.leaking_leg(world["sensors"])
    findings = await survey(crew, briefing.sections if sweep_all else leg)
    world = await crew.world()
    leak = locate(briefing, world["sensors"], findings)
    report: dict = {"blamed": leak}
    if sweep_all:
        report["rules"] = evidence_rules(briefing, world["sensors"], findings)
    operator = crew.robots["operate_valve"][0]
    tasks = isolation_plan(briefing, leak, world, operator)
    failures = await crew.run(f"Isolate L{leak} and restore the other consumers", tasks)
    for _ in range(2):
        if not failures:
            break
        # Finished steps are measured facts, so repeat only the rest, in the same order.
        rest = [t for t in tasks if t["id"] in failures]
        for task in rest:
            task["depends_on"] = [d for d in task["depends_on"] if d in failures]
        failures = await crew.run("Repeat unfinished steps", rest)
    return {**report, "failures": failures}
