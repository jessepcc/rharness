"""Verify matched single-environment RoboDojo runs and write one CSV row per episode."""

import argparse
import csv
import hashlib
import json
import math
from pathlib import Path


def _unique(pairs):
    data = dict(pairs)
    if len(data) != len(pairs):
        raise ValueError("Duplicate JSON key")
    return data


def _read(path):
    return json.loads(path.read_text(), object_pairs_hook=_unique)


def _number(value, maximum=math.inf):
    return type(value) in (int, float) and math.isfinite(value) and 0 <= value <= maximum


def _judge(path, count):
    result = _read(path)
    if (
        result.get("result_source") in {"simulator_plus_vlm_rubric", "simulator_plus_vlm_posthoc"}
        or "rubric_eval" in result
        or "vlm_adjudication" in result
    ):
        raise ValueError(f"{path}: expected original simulator results before VLM review")
    details = result["details"]
    if (
        type(result["eval_time"]) is not int
        or result["eval_time"] != count
        or set(details) != {str(i) for i in range(count)}
    ):
        raise ValueError(f"{path}: incomplete judge records")
    records = [details[str(i)] for i in range(count)]
    for item in records:
        if (
            type(item["layout_id"]) is not int
            or type(item["success"]) is not bool
            or not _number(item["score"], 1)
            or "error" in item
        ):
            raise ValueError(f"{path}: invalid simulator episode {item}")
    if len({r["layout_id"] for r in records}) != count:
        raise ValueError(f"{path}: duplicate layout")
    for field, scale, key in (("score", 100, "score"), ("success_rate", 1, "success")):
        expected = scale * sum(r[key] for r in records) / count
        if not _number(result[field], scale) or not math.isclose(result[field], expected):
            raise ValueError(f"{path}: inconsistent {field}")
    return records


def _motion(trial, policy, plan):
    path = trial / "motion.json"
    if not path.exists():
        if plan and not (trial / "rejected.txt").exists():
            raise ValueError(f"{trial}: missing motion record for submitted plan")
        return dict(
            fleet_status="rejected" if plan else "no_plan",
            chunks=0,
            acknowledged_chunks=0,
            planned_commands=0,
            observations=None,
        )
    log = _read(path)
    chunks = log["motions"]
    if not plan or log["policy"] != policy or len(chunks) > len(plan):
        raise ValueError(f"{path}: motion does not match policy or plan")
    for i, chunk in enumerate(chunks):
        if (chunk["robot"], chunk["skill"]) != (plan[i]["arm"], plan[i]["op"]):
            raise ValueError(f"{path}: motion does not match step {i}")
    # A terminal simulator step can prevent the next get_action and thus the last receipt.
    acknowledged = sum("terminal_joint_error_rad" in m for m in chunks)
    if any("terminal_joint_error_rad" not in m for m in chunks[:-1]):
        raise ValueError(f"{path}: missing intermediate motion receipt")
    return dict(
        fleet_status=log["run"]["status"],
        chunks=len(chunks),
        acknowledged_chunks=acknowledged,
        planned_commands=sum(m["commands"] for m in chunks),
        observations=log["observations"],
    )


def _episodes(folder, config):
    count = config["count"]
    if type(count) is not int or count < 1 or type(config["seed"]) is not int:
        raise ValueError(f"{folder}: invalid episode count or seed")
    records = _judge(folder / "judge/_result.json", count)
    trials = {}
    for trial in (folder / "driver/trials").iterdir():
        if not trial.is_dir():
            continue
        decision = _read(trial / "agent.json")
        if "order" not in decision:
            detail = decision.get("error", "missing episode order")
            raise ValueError(f"{trial}: incomplete agent exchange ({detail})")
        order = decision["order"]
        if type(order) is not int or order not in range(count) or order in trials:
            raise ValueError(f"{trial}: invalid or duplicate order")
        digest = hashlib.sha256((trial / "obs.npz").read_bytes()).hexdigest()
        if digest != decision["digest"] or decision["agent"] != config["agent"]:
            raise ValueError(f"{trial}: mismatched observation digest or agent")
        for field in ("model", "effort"):
            if field in config and decision.get(field) != config[field]:
                raise ValueError(f"{trial}: mismatched client {field}")
        plan = decision["plan"]
        error = decision.get("error", "")
        if (
            not isinstance(plan, list)
            or bool(plan) == bool(error)
            or not _number(decision["elapsed_s"])
        ):
            raise ValueError(f"{trial}: invalid decision")
        record = records[order]
        trials[order] = dict(
            key=config["key"],
            task=config["task"],
            seed=config["seed"],
            policy=config["policy"],
            agent=config["agent"],
            model=decision["model"],
            effort=decision.get("effort", ""),
            order=order,
            layout_id=record["layout_id"],
            token=trial.name,
            digest=digest,
            success=int(record["success"]),
            score=100 * record["score"],
            elapsed_s=decision["elapsed_s"],
            calls=len(decision["calls"]),
            plan_steps=len(plan),
            agent_error=error,
            **_motion(trial, config["policy"], plan),
        )
    if len(trials) != count:
        raise ValueError(f"{folder}: missing driver trials")
    episodes = [trials[i] for i in range(count)]
    # The exchange driver also logs token order independently of the agent reply.
    log = folder / "driver/server.log"
    if log.exists():
        tokens = [line[4:] for line in log.read_text().splitlines() if line.startswith("OBS ")]
        if tokens != [item["token"] for item in episodes]:
            raise ValueError(f"{log}: driver order disagrees with agent records")
    return episodes


def rows(directory: Path, matrix: Path | None = None) -> list[dict]:
    """Join bridge order to the judge's zero-based episode index, never directory order."""
    output, design, layouts, models = [], [], {}, {}
    for folder in sorted(directory.iterdir()):
        if not folder.is_dir():
            continue
        c = _read(folder / "config.json")
        if folder.name != c["key"]:
            raise ValueError(f"{folder}: mismatched run key")
        design.append([c[k] for k in ("key", "task", "agent", "policy", "count")])
        episodes = _episodes(folder, c)
        for item in episodes:
            selection = item["model"], item["effort"]
            if models.setdefault(c["agent"], selection) != selection:
                raise ValueError(f"{folder}: inconsistent agent model or effort")
        group = layouts.setdefault((c["task"], c["seed"]), {})
        pair = (c["agent"], c["policy"])
        if pair in group:
            raise ValueError(f"{folder}: duplicate agent/policy run")
        group[pair] = {e["layout_id"] for e in episodes}
        if group[pair] != next(iter(group.values())):
            raise ValueError(f"{folder}: unmatched layouts")
        output.extend(episodes)
    if not output:
        raise ValueError("No runs found")
    if matrix is not None and (
        sorted(design) != sorted(_read(matrix)) or any(r["seed"] != 0 for r in output)
    ):
        raise ValueError("Runs do not match the planned seed-zero matrix")
    return output


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument(
        "--matrix", type=Path, help="JSON rows [key, task, agent, policy, count] for seed zero"
    )
    args = parser.parse_args()
    try:
        data = rows(args.directory, args.matrix)
    except (OSError, ValueError, KeyError, TypeError) as exc:
        parser.error(str(exc))
    with args.output.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(data[0]))
        writer.writeheader()
        writer.writerows(data)


if __name__ == "__main__":
    main()
