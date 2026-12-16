"""Synthetic evidence for the single-environment RoboDojo run join."""

import csv
import json
import sys

import pytest

from benchmarks.dojo.summary import main, rows

from .fixtures import synthetic_cell, write


def test_judge_is_authoritative_even_without_final_feedback(tmp_path, monkeypatch):
    root = tmp_path / "runs"
    synthetic_cell(root)
    synthetic_cell(root, "r2", "codex", (8, 42))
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
    assert first["effort"] == timeout["effort"] == "max"


@pytest.mark.parametrize("field,value", [("model", "other"), ("effort", "medium")])
def test_client_declared_in_config_must_match_decisions(tmp_path, field, value):
    path = synthetic_cell(tmp_path) / "config.json"
    write(path, json.loads(path.read_text()) | {field: value})
    with pytest.raises(ValueError, match=f"mismatched client {field}"):
        rows(tmp_path)


def test_mixed_effort_rejected_even_without_config_declaration(tmp_path):
    path = synthetic_cell(tmp_path) / "driver/trials/aaa/agent.json"
    write(path, json.loads(path.read_text()) | {"effort": "medium"})
    with pytest.raises(ValueError, match="inconsistent"):
        rows(tmp_path)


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
    path = synthetic_cell(tmp_path) / "judge/_result.json"
    data = json.loads(path.read_text())
    target = data if key in data else data["details"]["0"]
    target[key] = value
    write(path, data)
    with pytest.raises(ValueError):
        rows(tmp_path)


@pytest.mark.parametrize("key,value", [("order", 0), ("digest", "bad"), ("agent", "codex")])
def test_ambiguous_trial(tmp_path, key, value):
    path = synthetic_cell(tmp_path) / "driver/trials/aaa/agent.json"
    write(path, json.loads(path.read_text()) | {key: value})
    with pytest.raises(ValueError):
        rows(tmp_path)


def test_missing_and_mismatched_cells(tmp_path):
    synthetic_cell(tmp_path)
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
    synthetic_cell(tmp_path, "r2", "codex", (42, 9))
    with pytest.raises(ValueError, match="layouts"):
        rows(tmp_path, matrix)


def test_cross_check_the_server_episode_order(tmp_path):
    path = synthetic_cell(tmp_path) / "driver/server.log"
    path.write_text("READY\nOBS zzz\nSTEP zzz 1\nOBS aaa\n")
    assert rows(tmp_path)[0]["token"] == "zzz"
    path.write_text("OBS aaa\nOBS zzz\n")
    with pytest.raises(ValueError, match="order"):
        rows(tmp_path)


def test_duplicate_json_keys(tmp_path):
    path = synthetic_cell(tmp_path) / "judge/_result.json"
    path.write_text('{"score": 0, ' + path.read_text()[1:])
    with pytest.raises(ValueError, match="Duplicate"):
        rows(tmp_path)


def test_exchange_deadline_is_not_a_model_failure(tmp_path):
    path = synthetic_cell(tmp_path) / "driver/trials/aaa/agent.json"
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
    path = synthetic_cell(tmp_path) / "judge/_result.json"
    write(path, json.loads(path.read_text()) | metadata)
    with pytest.raises(ValueError, match="original simulator"):
        rows(tmp_path)
