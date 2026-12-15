"""Synthetic evidence for the single-environment RoboDojo run join."""

import csv
import hashlib
import json
import sys

import pytest

from benchmarks.dojo.summary import main, rows


def write(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data))


def run(root, key="r1", agent="claude", layouts=(42, 8)):
    folder = root / key
    write(
        folder / "config.json",
        dict(key=key, task="press_by_number", agent=agent, policy="direct", seed=0, count=2),
    )
    write(
        folder / "judge/_result.json",
        dict(
            eval_time=2,
            success_rate=0.5,
            score=60,
            details={
                "1": dict(success=False, score=0.2, layout_id=layouts[1]),
                "0": dict(success=True, score=1, layout_id=layouts[0]),
            },
        ),
    )
    for order, token in enumerate(["zzz", "aaa"]):
        trial = folder / "driver/trials" / token
        decision = dict(
            order=order,
            agent=agent,
            model="test",
            elapsed_s=10,
            digest=hashlib.sha256(token.encode()).hexdigest(),
        )
        if order:
            decision.update(calls=[], plan=[], error="timeout")
        else:
            decision.update(calls=["observe", "submit"], plan=[{"arm": "left", "op": "home"}])
            write(
                trial / "motion.json",
                dict(
                    policy="direct",
                    observations=1,
                    run=dict(status="running"),
                    motions=[dict(skill="home", robot="left", commands=24)],
                ),
            )
        write(trial / "agent.json", decision)
        (trial / "obs.npz").write_bytes(token.encode())
    return folder


def test_judge_is_authoritative_even_without_final_feedback(tmp_path, monkeypatch):
    root = tmp_path / "runs"
    run(root)
    run(root, "r2", "codex", (8, 42))
    matrix = tmp_path / "matrix.json"
    write(
        matrix,
        [
            ["r1", "press_by_number", "claude", "direct", 2],
            ["r2", "press_by_number", "codex", "direct", 2],
        ],
    )
    output = tmp_path / "out.csv"
    monkeypatch.setattr(sys, "argv", ["summary", str(root), str(output), "--matrix", str(matrix)])
    main()
    with output.open() as f:
        first, timeout, second, _ = csv.DictReader(f)
    assert first["token"] == "zzz" and first["layout_id"] == "42"
    assert first["fleet_status"] == "running" and first["acknowledged_chunks"] == "0"
    assert first["success"] == "1" and first["score"] == "100"
    assert timeout["agent_error"] == "timeout" and timeout["chunks"] == "0"
    assert timeout["success"] == "0" and float(timeout["score"]) == 20
    assert second["layout_id"] == "8" and second["agent"] == "codex"


@pytest.mark.parametrize(
    "key,value",
    [
        ("score", 0.6),
        ("success_rate", 50),
        ("eval_time", 1),
        ("details", {}),
        ("success", 1),
        ("layout_id", 8),
        ("error", "runtime"),
    ],
)
def test_invalid_judge(tmp_path, key, value):
    path = run(tmp_path) / "judge/_result.json"
    data = json.loads(path.read_text())
    target = data if key in data else data["details"]["0"]
    target[key] = value
    write(path, data)
    with pytest.raises(ValueError):
        rows(tmp_path)


@pytest.mark.parametrize("key,value", [("order", 0), ("digest", "bad"), ("agent", "codex")])
def test_ambiguous_trial(tmp_path, key, value):
    path = run(tmp_path) / "driver/trials/aaa/agent.json"
    write(path, json.loads(path.read_text()) | {key: value})
    with pytest.raises(ValueError):
        rows(tmp_path)


def test_missing_and_mismatched_cells(tmp_path):
    run(tmp_path)
    matrix = tmp_path / "matrix.json"
    write(
        matrix,
        [
            ["r1", "press_by_number", "claude", "direct", 2],
            ["r2", "press_by_number", "codex", "direct", 2],
        ],
    )
    with pytest.raises(ValueError, match="matrix"):
        rows(tmp_path, matrix)
    run(tmp_path, "r2", "codex", (42, 9))
    with pytest.raises(ValueError, match="layouts"):
        rows(tmp_path, matrix)


def test_cross_check_the_server_episode_order(tmp_path):
    path = run(tmp_path) / "driver/server.log"
    path.write_text("READY\nOBS zzz\nSTEP zzz 1\nOBS aaa\n")
    assert rows(tmp_path)[0]["token"] == "zzz"
    path.write_text("OBS aaa\nOBS zzz\n")
    with pytest.raises(ValueError, match="order"):
        rows(tmp_path)


def test_duplicate_json_keys(tmp_path):
    path = run(tmp_path) / "judge/_result.json"
    path.write_text('{"score": 0, ' + path.read_text()[1:])
    with pytest.raises(ValueError, match="Duplicate"):
        rows(tmp_path)


def test_exchange_deadline_is_not_a_model_failure(tmp_path):
    path = run(tmp_path) / "driver/trials/aaa/agent.json"
    write(path, {"error": "No agent decision before deadline", "plan": []})
    with pytest.raises(ValueError, match="incomplete agent exchange"):
        rows(tmp_path)


@pytest.mark.parametrize(
    "metadata",
    [
        {"result_source": "simulator_plus_vlm_rubric"},
        {"result_source": "simulator_plus_vlm_posthoc"},
        {"rubric_eval": {}},
        {"vlm_adjudication": {}},
    ],
)
def test_cannot_mix_simulator_and_reviewed_results(tmp_path, metadata):
    path = run(tmp_path) / "judge/_result.json"
    write(path, json.loads(path.read_text()) | metadata)
    with pytest.raises(ValueError, match="original simulator"):
        rows(tmp_path)
