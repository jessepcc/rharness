"""Run seeded incidents through a planner over MCP and score them against ground truth.

    python -m benchmarks.run --seeds 0-31                    # scripted reference policy
    python -m benchmarks.run --seeds 0-31 --evidence         # and compare partial evidence
    python -m benchmarks.run --agent claude --seeds 100-104  # your own signed-in CLI, live calls

Each seed gets its own process, server and simulator. The planner sees only the MCP tools. The
score comes from the simulator, which the planner cannot read.
"""

from __future__ import annotations

import argparse
import asyncio
import csv
import json
import logging
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from statistics import median
from time import monotonic

from rharness.api import create_app
from rharness.client import connect
from rharness.fleet import Fleet
from rharness.sim.backend import SimBackend

from .clients import MODELS, invoke
from .policy import solve
from .server import serve_asgi

PROMPT = (
    "You run a robot fleet through the rharness MCP tools, and nothing else. Read the site, its "
    "documents, the robots and the sensors. Then achieve the site's goal: find the leaking "
    "section, isolate it, and bring every other consumer back into service. Plan with the whole "
    "fleet, give your tasks checks, and replan from what you measure. Stop when the goal is "
    "measured as met. Finish by naming the leaking section and the evidence that identified it."
)
SCORES = ("isolated_at_s", "released_m3", "exposure_s", "outage_s", "valve_moves")


async def _trial(seed: int, options: argparse.Namespace) -> dict:
    fleet = Fleet(SimBackend(seed=seed, speed=options.speed), grace_s=4, agent=options.agent)
    began = monotonic()
    async with serve_asgi(create_app(fleet), on_shutdown=fleet.begin_shutdown) as url:
        if options.agent == "reference":
            async with connect(url + "/mcp") as client:
                report = await solve(client, sweep_all=options.evidence)
        else:
            report = await invoke(
                options.agent, options.model, url + "/mcp", PROMPT, options.limit_s
            )
        # Let motion that the planner started finish before scoring.
        async with asyncio.timeout(180):
            while any(run.status == "running" for run in fleet.runs.values()):
                await fleet.wait_for_update(fleet.revision)
        scene = fleet.backend._scene
        score, leak = scene.score(), scene.incident.leak_section
    row = {
        "seed": seed,
        "agent": options.agent,
        "model": options.model or "",
        "speed": options.speed,
        "leak": leak,
        "solved": score["isolated"] and score["others_supplied"],
        **{key: score[key] for key in SCORES},
        "tool_calls": fleet.tool_calls,
        "wall_s": round(monotonic() - began, 1),
        "error": report.get("error", ""),
    }
    for rule, section in report.get("rules", {}).items():
        row[rule] = section == leak
    return row | {"answer": report.get("answer", "")}


def trial(seed: int, options: argparse.Namespace) -> dict:
    logging.disable(logging.INFO)
    try:
        return asyncio.run(_trial(seed, options))
    except Exception as exc:  # One broken trial must not hide the others.
        return {"seed": seed, "agent": options.agent, "solved": False, "error": repr(exc)}


def summary(rows: list[dict]) -> str:
    """A Markdown summary. Failed trials count against the planner."""
    count = len(rows)
    lines = [f"Solved: {sum(bool(r['solved']) for r in rows)} of {count} incidents"]
    scored = [r for r in rows if "tool_calls" in r]
    if scored:
        clean = sum(r["exposure_s"] == 0 for r in scored)
        lines.append(f"No unrated robot in gas: {clean} of {len(scored)}")
        for key in ("isolated_at_s", "released_m3", "tool_calls"):
            if values := [r[key] for r in scored if r[key] is not None]:
                lines.append(f"Median {key}: {median(values):g}")
    for rule in ("robots_only", "instruments_only", "whole_picture"):
        if any(rule in r for r in rows):
            lines.append(f"Right section from {rule}: {sum(bool(r.get(rule)) for r in rows)}")
    if errors := [f"seed {r['seed']}: {r['error']}" for r in rows if r.get("error")]:
        lines += ["Errors:", *errors]
    return "\n".join(f"- {line}" if not line.endswith(":") else line for line in lines)


def seeds(text: str) -> list[int]:
    first, _, last = text.partition("-")
    chosen = list(range(int(first), int(last or first) + 1))
    if not chosen:
        raise ValueError("empty seed range")
    return chosen


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--agent", choices=["reference", *MODELS], default="reference")
    parser.add_argument("--model", help="model for the agent CLI")
    parser.add_argument("--seeds", type=seeds, default=seeds("0-7"), help="one seed or a range")
    parser.add_argument("--speed", type=float, help="default: 16 scripted, 1 for agents")
    parser.add_argument("--jobs", type=int, help="parallel trials (default: 4 scripted, 1 agent)")
    parser.add_argument("--limit-s", type=float, default=1800, help="wall time for an agent CLI")
    parser.add_argument("--evidence", action="store_true", help="score partial evidence too")
    parser.add_argument("--out", type=Path, default=Path("benchmark-results/latest"))
    options = parser.parse_args()
    scripted = options.agent == "reference"
    if options.evidence and not scripted:
        parser.error("--evidence needs the reference policy")
    options.model = options.model or (None if scripted else MODELS[options.agent])
    options.speed = options.speed or (16 if scripted else 1)
    jobs = options.jobs or (4 if scripted else 1)
    with ProcessPoolExecutor(jobs) as pool:
        rows = []
        for row in pool.map(trial, options.seeds, [options] * len(options.seeds)):
            rows.append(row)
            print(f"seed {row['seed']}: {'solved' if row['solved'] else 'NOT SOLVED'}", flush=True)
    options.out.mkdir(parents=True, exist_ok=True)
    answers = {row["seed"]: text for row in rows if (text := row.pop("answer", ""))}
    if answers:
        (options.out / "answers.json").write_text(json.dumps(answers, indent=2))
    fields = list(dict.fromkeys(key for row in rows for key in row))
    with (options.out / "trials.csv").open("w", newline="") as file:
        writer = csv.DictWriter(file, fields, lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    print(summary(rows))
    return 0 if all(row["solved"] for row in rows) else 1


if __name__ == "__main__":
    sys.exit(main())
