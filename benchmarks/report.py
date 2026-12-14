"""Export one CSV row per trial. Recompute the shortest two-arm handoff from observations."""

import argparse
import csv
import json
import sys
from math import dist, isclose
from pathlib import Path


def distances(world: dict) -> dict[str, float]:
    """Enumerate all legal single handoffs in the standard two-arm relay cell."""
    available = {s["id"]: s for s in world["stations"] if not s["blocked"]}
    start = available[world["parcel"]["at"]]
    end = available[world["destination"]]
    costs = {}
    for name, pad in available.items():
        arms = set(pad["reachable_by"])
        if arms.intersection(start["reachable_by"]) and arms.intersection(end["reachable_by"]):
            costs[name] = dist(start["xyz"], pad["xyz"]) + dist(pad["xyz"], end["xyz"])
    return costs


def row(record: dict) -> dict:
    initial = record["initial"]
    costs = distances(initial)
    tasks = [task for run in record["runs"] for task in run["tasks"]]
    stations = {s["id"]: s["xyz"] for s in initial["stations"]}
    distance = sum(
        dist(stations[task["params"]["source"]], stations[task["params"]["target"]])
        for task in tasks
    )
    best = min(costs.values())
    delivered = record["delivered"]
    return {
        "agent": record["agent"],
        "model": record["model"],
        "seed": record["seed"],
        "mode": record["mode"],
        "level": record["level"],
        "words": len(record["prompt"].split()),
        "blocked": ",".join(s["id"] for s in initial["stations"] if s["blocked"]),
        "source": initial["parcel"]["at"],
        "destination": initial["destination"],
        "handoff": ",".join(t["params"]["target"] for t in tasks[:-1]),
        "best_pad": min(costs, key=costs.get),
        "best_m": round(best, 6),
        "path_m": round(distance, 6) if delivered else None,
        "shortest": delivered and isclose(best, distance),
        "delivered": delivered,
        "terminal_observed": record["observed"],
        "id_reported": record["reported_id"],
        "cli_exit": record["client"].get("exit"),
        "calls": len(record["calls"]),
        "dispatch_s": record["dispatch_s"],
        "motion_s": record["motion_s"],
        "elapsed_s": round(record["elapsed_s"], 6),
        "run_id": ",".join(r["id"] for r in record["runs"]),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    args = parser.parse_args()
    writer = None
    for path in sorted(args.directory.glob("*/*/result.json")):
        values = row(json.loads(path.read_text()))
        if writer is None:
            writer = csv.DictWriter(sys.stdout, fieldnames=values.keys())
            writer.writeheader()
        writer.writerow(values)
    if writer is None:
        parser.error("no trial records found")


if __name__ == "__main__":
    main()
