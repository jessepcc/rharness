"""Verify matched single-environment RoboDojo runs and write one CSV row per episode."""

import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
from typing import Any


def _unique(pairs: list[tuple[str, Any]]) -> dict[str, Any]:
    data = dict(pairs)
    if len(data) != len(pairs):
        raise ValueError("Duplicate JSON key")
    return data


def _read(path: Path) -> Any:
    return json.loads(path.read_text(), object_pairs_hook=_unique)


def _number(value: Any, maximum: float = math.inf) -> bool:
    return type(value) in (int, float) and math.isfinite(value) and 0 <= value <= maximum


def _judge(path: Path, count: int) -> list[dict[str, Any]]:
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
    if len({item["layout_id"] for item in records}) != count:
        raise ValueError(f"{path}: duplicate layout")
    for field, scale, key in (("score", 100, "score"), ("success_rate", 1, "success")):
        expected = scale * sum(item[key] for item in records) / count
        if not _number(result[field], scale) or not math.isclose(result[field], expected):
            raise ValueError(f"{path}: inconsistent {field}")
    return records


def _motion(
    trial: Path, policy: str, plan: list[dict[str, Any]], *, allow_empty: bool = False
) -> dict[str, Any]:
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
    if (not plan and not allow_empty) or log["policy"] != policy or len(chunks) > len(plan):
        raise ValueError(f"{path}: motion does not match policy or plan")
    for i, chunk in enumerate(chunks):
        if (chunk["robot"], chunk["skill"]) != (plan[i]["arm"], plan[i]["op"]):
            raise ValueError(f"{path}: motion does not match step {i}")
    # A terminal simulator step can prevent the next get_action and thus the last receipt.
    acknowledged = sum("terminal_joint_error_rad" in motion for motion in chunks)
    if any("terminal_joint_error_rad" not in motion for motion in chunks[:-1]):
        raise ValueError(f"{path}: missing intermediate motion receipt")
    return dict(
        fleet_status=log["run"]["status"],
        chunks=len(chunks),
        acknowledged_chunks=acknowledged,
        planned_commands=sum(motion["commands"] for motion in chunks),
        observations=log["observations"],
    )


def _feedback(trial: Path, decision: dict[str, Any], policy: str) -> dict[str, Any]:
    """Reconcile every choice with its camera packet and any resulting motion."""
    import numpy as np

    turns = decision["turns"]
    folder = trial / "turns"
    if not 1 <= len(turns) <= 33 or len(list(folder.glob("*.npz"))) != len(turns):
        raise ValueError(f"{trial}: missing or extra camera turns")
    steps, counts = [], []
    commands = 0
    for i, turn in enumerate(turns):
        packet = folder / f"{i:02}.npz"
        digest = hashlib.sha256(packet.read_bytes()).hexdigest()
        with np.load(packet, allow_pickle=False) as archive:
            receipt = json.loads(str(archive["feedback"]))
            if i == 0:
                with np.load(trial / "obs.npz", allow_pickle=False) as initial:
                    if any(not np.array_equal(initial[k], archive[k]) for k in initial):
                        raise ValueError(f"{trial}: initial observation changed")
        if (
            turn["digest"] != digest
            or receipt["revision"] != i
            or any(turn.get(k) != v for k, v in receipt.items())
        ):
            raise ValueError(f"{trial}: mismatched observation at turn {i}")
        last = i == len(turns) - 1
        reply = folder / f"{i:02}.json"
        if turn["terminal"]:
            if not last or reply.exists():
                raise ValueError(f"{trial}: action after terminal observation")
        elif _read(reply) != dict(revision=i, digest=digest, step=turn.get("step")):
            raise ValueError(f"{trial}: action differs from the recorded decision")
        if last and "step" in turn:
            raise ValueError(f"{trial}: missing post-action observation")
        if not last and ("step" not in turn or "shown_s" not in turn):
            raise ValueError(f"{trial}: incomplete action or unobserved decision")
        if turn["commands"] < commands or (i == 0 and turn["commands"]):
            raise ValueError(f"{trial}: invalid command order")
        if i:
            if turn["commands"] > commands:
                steps.append(turns[i - 1]["step"])
                counts.append(turn["commands"] - commands)
            elif turn["last_motion"]["status"] == "succeeded":
                raise ValueError(f"{trial}: successful motion without any commands")
        commands = turn["commands"]
    if not steps and not (trial / "motion.json").exists():
        motion = _motion(trial, policy, [])
    else:
        motion = _motion(trial, policy, steps, allow_empty=True)
        if motion["chunks"] != len(steps) or motion["observations"] != commands + 1:
            raise ValueError(f"{trial}: inconsistent feedback and motion counts")
        for i, count in enumerate(counts, 1):
            planned = len(_read(trial / f"chunk-{i:02}.json"))
            interrupted = i == len(counts) and turns[-1]["terminal"] and count < planned
            if count != planned and not interrupted:
                raise ValueError(f"{trial}: incomplete nonterminal motion")
    return dict(
        **motion,
        views=sum("shown_s" in turn for turn in turns),
        rejected=len(turns) - 1 - len(steps),
        executed_commands=commands,
    )


def _episodes(folder: Path, config: dict[str, Any]) -> list[dict[str, Any]]:
    count = config["count"]
    if type(count) is not int or count < 1 or type(config["seed"]) is not int:
        raise ValueError(f"{folder}: invalid episode count or seed")
    records = _judge(folder / "judge/_result.json", count)
    trials: dict[int, dict[str, Any]] = {}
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
        error = decision.get("error", "")
        if not _number(decision["elapsed_s"]) or config.get("mode") != decision.get("mode"):
            raise ValueError(f"{trial}: invalid decision")
        if config.get("mode") == "closed-loop":
            motion = _feedback(trial, decision, config["policy"])
            step_count = len(decision["turns"]) - 1
        else:
            plan = decision["plan"]
            if not isinstance(plan, list) or bool(plan) == bool(error):
                raise ValueError(f"{trial}: invalid decision")
            step_count = len(plan)
            motion = _motion(trial, config["policy"], plan)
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
            plan_steps=step_count,
            agent_error=error,
            **motion,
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


def rows(directory: Path, matrix: Path | None = None) -> list[dict[str, Any]]:
    """Join bridge order to the judge's zero-based episode index, never directory order."""
    output: list[dict[str, Any]] = []
    design: list[list[Any]] = []
    layouts: dict[tuple[str, int], dict[tuple[tuple[str, str | None], str], set[int]]] = {}
    models: dict[tuple[str, str | None], tuple[str, str]] = {}
    for folder in sorted(directory.iterdir()):
        if not folder.is_dir():
            continue
        config = _read(folder / "config.json")
        if folder.name != config["key"]:
            raise ValueError(f"{folder}: mismatched run key")
        design.append([config[k] for k in ("key", "task", "agent", "policy", "count")])
        episodes = _episodes(folder, config)
        if output and ("views" in output[0]) != ("views" in episodes[0]):
            raise ValueError("Keep open-loop and closed-loop summaries separate")
        # A feedback comparison may run the same CLI at two explicitly selected settings.
        client = (
            config["agent"],
            config.get("effort") if config.get("mode") == "closed-loop" else None,
        )
        for item in episodes:
            selection = item["model"], item["effort"]
            if models.setdefault(client, selection) != selection:
                raise ValueError(f"{folder}: inconsistent agent model or effort")
        group = layouts.setdefault((config["task"], config["seed"]), {})
        pair = (client, config["policy"])
        if pair in group:
            raise ValueError(f"{folder}: duplicate agent/policy run")
        group[pair] = {episode["layout_id"] for episode in episodes}
        if group[pair] != next(iter(group.values())):
            raise ValueError(f"{folder}: unmatched layouts")
        output.extend(episodes)
    if not output:
        raise ValueError("No runs found")
    if matrix is not None and (
        sorted(design) != sorted(_read(matrix)) or any(row["seed"] != 0 for row in output)
    ):
        raise ValueError("Runs do not match the planned seed-zero matrix")
    return output


def main() -> None:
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
    with args.output.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(data[0]))
        writer.writeheader()
        writer.writerows(data)


if __name__ == "__main__":
    main()
