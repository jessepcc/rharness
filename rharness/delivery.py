"""Route a single object over the transfers offered by the live skill registry."""

from collections.abc import Iterable
from dataclasses import dataclass
from itertools import permutations
from math import dist

import networkx as nx

from .contracts import Manifest, Plan, Task


@dataclass(frozen=True)
class Station:
    id: str
    label: str
    xyz: tuple[float, float, float]


@dataclass(frozen=True)
class Transfer:
    robot: str
    skill: str
    source: str
    target: str


class DeliveryGraph:
    """Locations are nodes. Every admissible transfer is a robot-labelled edge."""

    def __init__(
        self, stations: Iterable[Station], manifests: Iterable[Manifest], blocked: set[str]
    ) -> None:
        self.stations = {s.id: s for s in stations}
        self._graph = nx.DiGraph()
        self._graph.add_nodes_from(key for key in self.stations if key not in blocked)
        self.reach = {key: set() for key in self.stations}
        for manifest in manifests:
            if manifest.mode != "autonomous":
                continue
            for skill in manifest.skills:
                if skill.effect != "relocate":
                    continue
                for source, target in permutations(self.stations, 2):
                    try:
                        skill.resolve({"source": source, "target": target})
                    except ValueError:
                        continue
                    self.reach[source].add(manifest.id)
                    self.reach[target].add(manifest.id)
                    if source in blocked or target in blocked:
                        continue
                    leg = Transfer(manifest.id, skill.name, source, target)
                    length = dist(self.stations[source].xyz, self.stations[target].xyz)
                    # Break equal-cost ties deterministically, independent of discovery order.
                    edge = self._graph.get_edge_data(source, target)
                    if edge is None or (leg.robot, leg.skill) < (
                        edge["leg"].robot,
                        edge["leg"].skill,
                    ):
                        self._graph.add_edge(source, target, weight=length, leg=leg)

    def route(self, source: str | None, target: str) -> list[Transfer]:
        if source is None:
            raise ValueError("Parcel is not at a verified station")
        if source not in self._graph or target not in self._graph:
            raise ValueError("Unknown or blocked station")
        try:
            path = nx.shortest_path(self._graph, source, target, weight="weight")
        except nx.NetworkXNoPath as exc:
            raise ValueError("No reachable route. Check the robots and available pads.") from exc
        return [self._graph[u][v]["leg"] for u, v in nx.utils.pairwise(path)]

    def plan(self, parcel: str, source: str | None, target: str) -> Plan:
        tasks = []
        for leg in self.route(source, target):
            # A single object cannot start its next transfer until the preceding release.
            tasks.append(
                Task(
                    id=f"move_{len(tasks) + 1}",
                    robot=leg.robot,
                    skill=leg.skill,
                    params={"source": leg.source, "target": leg.target},
                    depends_on=[tasks[-1].id] if tasks else [],
                )
            )
        if not tasks:
            raise ValueError("The parcel is already at the destination")
        return Plan(goal=f"Deliver the {parcel} to {self.stations[target].label}", tasks=tasks)
