"""Test-only reference route. The harness never plans, so tests derive a plan independently."""

from dataclasses import dataclass
from math import dist


@dataclass(frozen=True)
class Leg:
    robot: str
    skill: str
    source: str
    target: str


def arms_at(scene, station):
    return {arm for arm, points in scene.reach.items() if station in points}


def route(scene, source, target, blocked=frozenset()):
    """Shortest one- or two-transfer chain over the scene's reach, avoiding blocked pads."""

    def xyz(key):
        return scene.stations[key].xyz

    options = [
        (dist(xyz(source), xyz(target)), [Leg(arm, "carry", source, target)])
        for arm in sorted(arms_at(scene, source) & arms_at(scene, target))
    ]
    for pad in scene.stations:
        if pad in blocked or pad in (source, target):
            continue
        cost = dist(xyz(source), xyz(pad)) + dist(xyz(pad), xyz(target))
        for first in sorted(arms_at(scene, source) & arms_at(scene, pad)):
            for second in sorted(arms_at(scene, pad) & arms_at(scene, target)):
                if first != second:
                    legs = [Leg(first, "carry", source, pad), Leg(second, "carry", pad, target)]
                    options.append((cost, legs))
    if not options:
        raise ValueError("No reachable route")
    return min(options, key=lambda option: option[0])[1]


def plan_for(relay, goal="Deliver the parcel"):
    """Build a plan from the public relay observation, as an external agent would."""
    from benchmarks.report import distances

    stations = {s["id"]: s for s in relay["stations"]}
    source, target = relay["parcel"]["at"], relay["destination"]
    reach = {key: set(station["reachable_by"]) for key, station in stations.items()}

    def leg(index, robot, a, b):
        return {
            "id": f"leg_{index}",
            "robot": robot,
            "skill": "carry",
            "params": {"source": a, "target": b},
            "depends_on": [f"leg_{index - 1}"] if index else [],
        }

    direct = sorted(reach[source] & reach[target])
    if direct:
        return {"goal": goal, "tasks": [leg(0, direct[0], source, target)]}
    costs = distances(relay)
    pad = min(costs, key=lambda key: (costs[key], key))
    first = sorted(reach[source] & reach[pad])[0]
    second = sorted(reach[pad] & reach[target])[0]
    return {"goal": goal, "tasks": [leg(0, first, source, pad), leg(1, second, pad, target)]}
