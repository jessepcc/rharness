"""The benchmark's own bookkeeping. No model is called."""

import json
from pathlib import Path

import pytest

from benchmarks.clients import MODELS, command, response
from benchmarks.run import seeds, summary


def test_every_client_is_limited_to_the_trial_server(tmp_path: Path):
    url = "http://127.0.0.1:1234/mcp"
    for agent, model in MODELS.items():
        cwd = tmp_path / agent
        cwd.mkdir()
        line = " ".join(command(agent, model, url, "Prompt", cwd))
        config = cwd / ".agents" / "mcp_config.json"
        assert url in line + (config.read_text() if config.exists() else "")
        assert model in line and "rharness" in line
    with pytest.raises(ValueError):
        command("other", "model", url, "Prompt", tmp_path)


def test_answers_keep_the_final_text_and_token_counts():
    lines = [
        {"type": "item.completed", "item": {"type": "agent_message", "text": "L3 leaks"}},
        {"type": "turn.completed", "usage": {"input_tokens": 7}},
    ]
    assert response("codex", "\n".join(map(json.dumps, lines))) == (
        "L3 leaks",
        {"input_tokens": 7},
    )
    assert response("claude", json.dumps({"result": "L3"})) == ("L3", {})


def test_a_crashed_trial_counts_as_unsolved():
    good = {
        "seed": 1,
        "solved": True,
        "tool_calls": 30,
        "exposure_s": 0,
        "isolated_at_s": 80.0,
        "released_m3": 4.0,
        "error": "",
    }
    text = summary([good, {"seed": 2, "solved": False, "error": "boom"}])
    assert "Solved: 1 of 2" in text and "seed 2: boom" in text


def test_seed_ranges():
    assert seeds("4") == [4] and seeds("2-4") == [2, 3, 4]
    with pytest.raises(ValueError):
        seeds("4-2")
