"""Closed-loop integration on a synthetic arm echo. No model or simulator score."""

import asyncio
import hashlib
import json

import pytest
from mcp import ClientSession
from mcp.client.streamable_http import streamable_http_client

pytest.importorskip("scipy")
from benchmarks.dojo import feedback, wire
from benchmarks.dojo.server import FeedbackSession, snapshot
from benchmarks.dojo.summary import _feedback
from benchmarks.dojo.wire import _Model, serve_policy

from .fixtures import HOME, PICK, PLACE, sample


async def test_feedback_recover_and_verify(tmp_path, urdf, monkeypatch):
    pytest.importorskip("client_server")
    from client_server.ws.model_client import WsModelClient

    from benchmarks.dojo.deploy import eval_one_episode

    monkeypatch.delenv("RHARNESS_FRAME_ONLY", raising=False)
    session = FeedbackSession(urdf, "centered", tmp_path, "codex")
    obs = sample()

    class Env:
        count = 0
        step_lim = 550

        def get_obs(self):
            return obs

        def take_action(self, action):
            self.count += 1
            obs["state"].update(action)
            obs["vision"]["cam_head"]["color"][0, 0] = self.count % 256

        def is_episode_end(self):
            return self.count > 0 and len(session.driver.records) == 3

    env = Env()
    checks = []

    async def invoke(client, model, url, prompt, limit, *, effort):
        assert limit is None and client == "codex"
        async with (
            streamable_http_client(url) as (read, write, _),
            ClientSession(read, write) as mcp,
        ):
            await mcp.initialize()

            async def act(i, step):
                return await mcp.call_tool("act", {"revision": i, "step": step})

            def receipt(reply):
                assert not reply.isError, reply
                assert len([e for e in reply.content if e.type == "image"]) == 4
                return json.loads(reply.content[0].text)

            assert (await act(0, HOME)).isError
            first = await mcp.call_tool("observe", {})
            assert receipt(first)["revision"] == 0
            assert receipt(first)["command_limit"] == 550
            missed = receipt(await act(0, PICK | {"u": 639, "v": 0}))
            assert "Unreachable" in missed["last_motion"]["message"]
            assert missed["commands"] == env.count == 0
            assert (await act(0, PICK)).isError
            assert (await act(1, PLACE)).isError
            picked = await act(1, PICK)
            assert receipt(picked)["grippers_after_pick"] == ["left"]
            assert receipt(picked)["commands"] == env.count > 0
            assert picked.content[3].data != first.content[3].data
            assert (await act(2, PICK)).isError
            placed = receipt(await act(2, PLACE))
            assert not placed["grippers_after_pick"]
            assert placed["commands"] > receipt(picked)["commands"]
            last = receipt(await act(3, HOME))
            assert last["terminal"] and last["commands"] == env.count
            assert (await act(4, HOME)).isError
            checks.append("ended")
        return {"exit": 0, "answer": "private"}

    monkeypatch.setattr(feedback, "invoke", invoke)

    def run(url):
        with WsModelClient(
            url=url, evaluation_id="feedback", trial_id="1", request_timeout_s=10
        ) as client:
            eval_one_episode(env, client)

    async with serve_policy(session) as url, asyncio.timeout(20):
        await asyncio.to_thread(run, url)
        assert checks == ["ended"]
        trial = session.episode
        decision = json.loads((trial / "agent.json").read_text())
        assert "private" not in str(decision)
        record = _feedback(trial, decision, "centered")
        assert record["views"] == 5 and record["rejected"] == 1
        assert record["chunks"] == 3 and record["executed_commands"] == env.count
        assert len(list(trial.glob("chunk*"))) == 3
        decision["turns"][1]["step"]["arm"] = "right"
        with pytest.raises(ValueError, match="differs"):
            _feedback(trial, decision, "centered")
        await session.reset()


async def test_stale_exchange_rejected_before_action(urdf, tmp_path):
    agent = FeedbackSession(urdf, "direct", tmp_path, "exchange")
    obs = sample()
    agent.observe(obs)
    task = asyncio.create_task(agent.predict(obs))
    turn = agent.episode / "turns/00.npz"
    async with asyncio.timeout(5):
        while not turn.exists():
            await asyncio.sleep(0.02)
            assert not task.done()
        stale = hashlib.sha256(snapshot(obs)).hexdigest()
        turn.with_suffix(".json").write_text(json.dumps(dict(revision=0, digest=stale, step=HOME)))
        with pytest.raises(ValueError, match="current observation"):
            await task
    assert not agent.driver.records
    await agent.reset()


async def test_terminal_observation_mid_skill(urdf, tmp_path, monkeypatch):
    """The judge can finish before the last commanded waypoint."""
    session = FeedbackSession(urdf, "direct", tmp_path, "codex")
    obs = sample()
    obs["command_limit"] = 1

    async def invoke(client, model, url, prompt, limit, *, effort):
        async with (
            streamable_http_client(url) as (read, write, _),
            ClientSession(read, write) as mcp,
        ):
            await mcp.initialize()
            await mcp.call_tool("observe", {})
            response = await mcp.call_tool("act", {"revision": 0, "step": PICK})
            receipt = json.loads(response.content[0].text)
            assert receipt["terminal"] and receipt["commands"] == 1
            assert (await mcp.call_tool("act", {"revision": 1, "step": HOME})).isError
        return {"exit": 0}

    monkeypatch.setattr(feedback, "invoke", invoke)
    try:
        async with asyncio.timeout(10):
            session.observe(obs)
            chunk = await session.predict(obs)
            assert len(chunk) > 1
            obs["state"].update(chunk[0])
            session.observe(obs)
            await session.end_episode(obs)
            decision = json.loads((session.episode / "agent.json").read_text())
            record = _feedback(session.episode, decision, "direct")
            assert record["executed_commands"] == 1
            assert record["planned_commands"] == len(chunk)
            assert record["views"] == 2 and record["chunks"] == 1
    finally:
        await session.reset()


async def test_client_failure_stops_without_motion(urdf, tmp_path, monkeypatch):
    async def missing_client(*args, **kwargs):
        raise FileNotFoundError("client unavailable")

    monkeypatch.setattr(feedback, "invoke", missing_client)
    session = FeedbackSession(urdf, "direct", tmp_path, "codex")
    try:
        obs = sample()
        session.observe(obs)
        async with asyncio.timeout(5):
            assert await session.predict(obs) is None
        decision = json.loads((session.episode / "agent.json").read_text())
        assert decision["error"] == "FileNotFoundError"
        record = _feedback(session.episode, decision, "direct")
        assert record["executed_commands"] == record["views"] == 0
    finally:
        await session.reset()


async def test_planning_poll_preserves_single_prediction(monkeypatch):
    event = asyncio.Event()
    calls = []

    class Slow:
        def reset(self):
            pass

        async def predict(self, obs):
            calls.append(obs)
            await event.wait()
            return None

    monkeypatch.setattr(wire, "POLL_INTERVAL_S", 0.01)
    model = _Model(Slow(), {"left_arm_joint_state": 6})
    await model.reset()
    await model.update_obs(sample())
    for _ in range(3):
        assert await model.poll_action() == {"pending": True}
    with pytest.raises(ValueError, match="pending"):
        await model.update_obs(sample())
    event.set()
    assert await model.poll_action() == {"pending": False, "actions": None}
    assert len(calls) == 1
    await model.update_obs(sample())
    event.clear()
    assert (await model.poll_action())["pending"]
    await model.reset()
    assert model._pending is None


async def test_slow_tool_returns_pending_without_resending(monkeypatch):
    released = asyncio.Event()
    writes = []

    class Paused:
        async def read(self, revision):
            if revision:
                await released.wait()
            return snapshot(
                sample(),
                feedback=dict(revision=revision, terminal=bool(revision), grippers_after_pick=[]),
            )

        async def write(self, revision, reply):
            writes.append(reply)

    async def invoke(client, model, url, prompt, limit, *, effort):
        async with (
            streamable_http_client(url) as (read, write, _),
            ClientSession(read, write) as mcp,
        ):
            await mcp.initialize()
            await mcp.call_tool("observe", {})
            action = dict(revision=0, step=HOME)
            reply = await mcp.call_tool("act", action)
            assert "pending" in reply.content[0].text
            assert (await mcp.call_tool("act", action)).isError
            released.set()
            await asyncio.sleep(0.05)
            assert (await mcp.call_tool("act", dict(action, revision=1))).isError
            final = await mcp.call_tool("observe", {})
            assert json.loads(final.content[0].text)["terminal"]
        return {"exit": 0}

    monkeypatch.setattr(feedback, "MCP_WAIT_S", 0.01)
    monkeypatch.setattr(feedback, "invoke", invoke)
    result = await feedback.play("claude", Paused())
    assert len(writes) == 1 and writes[0]["step"] == HOME
    assert len(result["turns"]) == 2
    assert "error" not in result
