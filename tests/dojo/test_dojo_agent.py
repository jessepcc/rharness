"""Exercise the real loopback tools without spending model account usage in CI."""

import base64
import io
import json

import numpy as np
import pytest
from mcp import ClientSession
from mcp.client.streamable_http import streamable_http_client
from PIL import Image

from benchmarks.dojo import agent

PICK = {"op": "pick", "arm": "left", "u": 120, "v": 250, "z_mm": 50}
PLACE = PICK | {"op": "place", "u": 200}
HOME = {"op": "home", "arm": "left"}


def observation():
    pixels = np.full((480, 640, 3), [210, 4, 8], dtype=np.uint8)
    return {
        "instruction": "test instruction",
        "extra_info": {"detailed_instruction": "test details", "solution": "hidden"},
        "state": {"right_ee_joint_state": np.array([1.0]), "truth": "hidden"},
        "vision": {name: {"color": pixels, "depth": "hidden"} for name in agent.CAMERAS},
        "action": {"left_arm_joint_state": "hidden"},
    }


async def test_mcp_observe_and_atomic_submission(monkeypatch):
    async def invoke(client, model, url, prompt, limit, *, effort):
        assert effort == "medium"
        assert client == "codex" and model == agent.MODELS["codex"]
        assert limit == 83 and prompt == agent.PROMPT
        assert url.startswith("http://127.0.0.1:")
        async with (
            streamable_http_client(url) as (read, write, _),
            ClientSession(read, write) as session,
        ):
            await session.initialize()
            assert {t.name for t in (await session.list_tools()).tools} == {"observe", "submit"}

            async def submit(steps):
                return await session.call_tool("submit", {"steps": steps})

            assert (await submit([HOME])).isError
            reply = await session.call_tool("observe", {})
            assert not reply.isError
            assert json.loads(reply.content[0].text) == {
                "instruction": "test instruction",
                "detailed_instruction": "test details",
                "state": {"right_ee_joint_state": [1.0]},
            }
            images = [
                Image.open(io.BytesIO(base64.b64decode(item.data)))
                for item in reply.content
                if item.type == "image"
            ]
            assert [im.size for im in images] == [(640, 480), (1360, 1016), (640, 480), (640, 480)]
            assert images[0].getpixel((0, 0)) == (210, 4, 8)
            for steps in ([], [HOME] * 33, [PICK, PICK], [PLACE], [PICK, PLACE | {"arm": "right"}]):
                assert (await submit(steps)).isError
            assert not (await submit([PICK, PLACE, HOME])).isError
            assert (await submit([HOME])).isError
        return {"exit": 0, "answer": "private", "usage": {"input_tokens": 10}}

    monkeypatch.setattr(agent, "invoke", invoke)
    result = await agent.decide("codex", observation())
    assert result["plan"] == [PICK | {"yaw_deg": 0}, PLACE | {"yaw_deg": 0}, HOME]
    assert "error" not in result and "answer" not in result
    assert "observe" in result["calls"] and result["usage"] == {"input_tokens": 10}


@pytest.mark.parametrize(
    "invalid",
    [
        {"u": 640},
        {"v": -1},
        {"u": False},
        {"z_mm": -1},
        {"repeat": 13},
        {"op": "move"},
        {"extra": 0},
    ],
)
def test_rejects_invalid_step(invalid):
    with pytest.raises(ValueError):
        agent.Step(**(PICK | invalid))


def test_tap_repetitions_and_missing_coordinates():
    tap = PICK | {"op": "tap", "repeat": 12}
    assert agent._validate([agent.Step(**tap)]) == [tap | {"yaw_deg": 0}]
    with pytest.raises(ValueError, match="require"):
        agent._validate([agent.Step(op="pick", arm="left")])
    with pytest.raises(ValueError, match="repeat"):
        agent._validate([agent.Step(**PICK, repeat=2)])


@pytest.mark.parametrize("outcome", [{"error": "timeout"}, {"exit": 0}, {"exit": 1}])
async def test_cli_failure_or_absent_plan(monkeypatch, outcome):
    async def invoke(*args, **kwargs):
        return outcome

    monkeypatch.setattr(agent, "invoke", invoke)
    result = await agent.decide("agy", observation())
    assert result["error"] and not result["plan"] and not result["calls"]


async def test_max_selection_survives_timeout(monkeypatch):
    async def invoke(client, model, url, prompt, limit, *, effort):
        assert (client, model, effort, limit) == ("claude", "claude-opus-5-5", "max", 83)
        return {"error": "timeout"}

    monkeypatch.setattr(agent, "invoke", invoke)
    result = await agent.decide("claude", observation(), model="claude-opus-5-5", effort="max")
    assert result["error"] == "timeout" and result["effort"] == "max"
    assert result["model"] == "claude-opus-5-5" and not result["plan"]
