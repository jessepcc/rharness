"""End-to-end policy transport with explicitly synthetic feedback, no simulator."""

import asyncio
import json

import numpy as np
import pytest

pytest.importorskip("scipy")
from benchmarks.dojo.server import Session, load_obs, snapshot
from benchmarks.dojo.wire import serve_policy

from .fixtures import HOME, TAP, sample


def test_empty_image_is_not_a_camera_check():
    obs = sample()
    obs["vision"]["cam_left_wrist"]["color"][:] = 0
    with pytest.raises(ValueError, match="camera"):
        snapshot(obs)


async def test_local_session_forwards_model_and_effort(urdf, tmp_path, monkeypatch):
    from benchmarks.dojo import agent

    async def decide(client, obs, *, model, effort):
        assert (client, model, effort) == ("codex", "gpt-6.3-astra", "max")
        return {"plan": [], "error": "timeout"}

    monkeypatch.setattr(agent, "decide", decide)
    session = Session(urdf, "direct", tmp_path, "codex", model="gpt-6.3-astra", effort="max")
    obs = sample()
    session.observe(obs)
    decision = await session.decision(obs)
    assert decision["order"] == 0 and decision["error"] == "timeout"


@pytest.mark.parametrize("steps", [[], [TAP, HOME | {"arm": "right"}]])
async def test_run_xpolicy(steps, urdf, tmp_path, monkeypatch):
    pytest.importorskip("client_server")
    from client_server.ws.model_client import WsModelClient

    from benchmarks.dojo.deploy import eval_one_episode

    monkeypatch.delenv("RHARNESS_FRAME_ONLY", raising=False)
    agent = Session(urdf, "direct", tmp_path, "exchange")
    obs = sample()

    class Env:
        count = 0

        def get_obs(self):
            return obs

        def take_action(self, action):
            self.count += 1
            obs["state"].update(action)

        def is_episode_end(self):
            return False

    env = Env()

    def run(url):
        with WsModelClient(
            url=url, evaluation_id="session", trial_id="test", request_timeout_s=10
        ) as client:
            client.call("reset")
            eval_one_episode(env, client)

    async with serve_policy(agent) as url, asyncio.timeout(15):
        loop = asyncio.create_task(asyncio.to_thread(run, url))
        while agent.episode is None:
            if loop.done():
                await loop
                pytest.fail("No observation")
            await asyncio.sleep(0.05)
        stored = load_obs(agent.episode / "obs.npz")
        assert stored["extra_info"] == {"detailed_instruction": "Test"}
        assert np.array_equal(
            stored["vision"]["cam_head"]["color"], obs["vision"]["cam_head"]["color"]
        )
        (agent.episode / "decision.json").write_text(json.dumps({"plan": steps}))
        await loop
        if steps:
            assert agent.run.status == "succeeded"
            assert env.count == sum(m["commands"] for m in agent.driver.records)
            assert agent.frames == env.count + 1
        else:
            assert env.count == 0 and agent.fleet is None
        await agent.reset()
        assert agent.episode is None


@pytest.mark.parametrize("closed_loop", [False, True])
async def test_server_cli_forwards_model_and_effort(closed_loop, urdf, tmp_path, monkeypatch):
    from contextlib import asynccontextmanager

    from benchmarks.dojo import server
    from benchmarks.dojo.server import FeedbackSession

    entered = asyncio.Event()
    captured = []

    @asynccontextmanager
    async def fake_serve(session, *, port):
        captured.append((session, port))
        entered.set()
        yield f"ws://127.0.0.1:{port}"

    monkeypatch.setattr(server, "serve_policy", fake_serve)
    out = tmp_path / ("fb" if closed_loop else "open")
    argv = [
        "--urdf",
        str(urdf),
        "--out",
        str(out),
        "--port",
        "19123",
        "--policy",
        "direct",
        "--agent",
        "codex",
        "--model",
        "gpt-6.3-astra",
        "--effort",
        "max",
    ]
    if closed_loop:
        argv.append("--closed-loop")
    args = server.build_parser().parse_args(argv)
    task = asyncio.create_task(server.serve(args))
    await asyncio.wait_for(entered.wait(), timeout=2)
    task.cancel()
    with pytest.raises(asyncio.CancelledError):
        await task

    session, port = captured[0]
    assert port == 19123
    assert isinstance(session, FeedbackSession) is closed_loop
    assert (session.model, session.effort) == ("gpt-6.3-astra", "max")


@pytest.mark.parametrize(
    "extra",
    [
        ["--agent", "agy", "--effort", "max"],
        ["--agent", "exchange", "--model", "gpt-6.3-astra"],
        ["--agent", "exchange", "--effort", "max"],
    ],
)
def test_server_cli_rejects_incompatible_model_or_effort(
    extra, urdf, tmp_path, monkeypatch, capsys
):
    import sys

    from benchmarks.dojo import server

    monkeypatch.setattr(
        sys,
        "argv",
        [
            "server",
            "--urdf",
            str(urdf),
            "--out",
            str(tmp_path / "out"),
            "--policy",
            "direct",
            *extra,
        ],
    )
    with pytest.raises(SystemExit) as exc:
        server.main()
    assert exc.value.code == 2
    assert "error:" in capsys.readouterr().err
