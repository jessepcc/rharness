"""A real MCP client exercises both interfaces without inference accounts or model calls."""

import asyncio
import json
import sys
from datetime import UTC, datetime

import httpx
import pytest
from mcp import ClientSession
from mcp.client.streamable_http import streamable_http_client

from benchmarks.clients import command, response
from benchmarks.report import distances, row
from benchmarks.run import MODES, TrialFleet, endpoint, instruction, schedule, score
from rharness.__main__ import main
from rharness.relay import RelayBackend


@pytest.mark.parametrize("mode", MODES)
async def test_agent_sees_only_the_selected_interface(mode):
    backend = RelayBackend(seed=7, speed=10)
    fleet = TrialFleet(backend)
    await fleet.start()
    try:
        initial = backend.telemetry()["relay"]
        first, second = initial["route"]
        # Select a feasible alternative independently of the shortest route.
        pad = next(
            s["id"]
            for s in initial["stations"]
            if len(s["reachable_by"]) == 2 and s["id"] != first["target"]
        )
        plan = {
            "goal": "Delivery",
            "tasks": [
                {
                    "id": "pickup",
                    "robot": first["robot"],
                    "skill": first["skill"],
                    "params": {"source": first["source"], "target": pad},
                },
                {
                    "id": "finish",
                    "robot": second["robot"],
                    "skill": second["skill"],
                    "params": {"source": pad, "target": initial["destination"]},
                    "depends_on": ["pickup"],
                },
            ],
        }
        async with endpoint(fleet, mode) as url:
            started = datetime.now(UTC)
            async with httpx.AsyncClient(trust_env=False) as client:
                assert (await client.get(url.removesuffix("mcp") + "api/state")).status_code == 404
            async with (
                streamable_http_client(url) as (read, write, _),
                ClientSession(read, write) as session,
            ):
                await session.initialize()
                names = {tool.name for tool in (await session.list_tools()).tools}
                assert (
                    names
                    == set(fleet.tools)
                    == {
                        "list_robots",
                        "get_world_state",
                        "get_snapshot",
                        "wait_for_event",
                        "cancel_skill",
                        MODES[mode],
                    }
                )
                forbidden = "deliver_parcel" if mode == "plan" else "dispatch_plan"
                assert (await session.call_tool(forbidden, {})).isError
                assert not fleet.runs
                world = (await session.call_tool("get_world_state", {})).structuredContent
                assert ("route" in world["relay"]) == (mode == "goal")
                args = {"destination": initial["destination"]} if mode == "goal" else {"plan": plan}
                reply = (await session.call_tool(MODES[mode], args)).structuredContent
                assert not score(fleet, initial, {"answer": "done"}, started)["delivered"]
                cursor = reply["cursor"]
                async with asyncio.timeout(20):
                    while True:
                        event = (
                            await session.call_tool(
                                "wait_for_event", {"after": cursor, "timeout_s": 5}
                            )
                        ).structuredContent
                        world = event["world"]
                        assert ("route" in world["relay"]) == (mode == "goal")
                        cursor = event["cursor"]
                        if world["runs"][0]["status"] != "running":
                            break
                scored = score(fleet, initial, {"answer": reply["run_id"]}, started)
                assert scored["delivered"] and scored["observed"] and scored["reported_id"]
                assert scored["dispatch_s"] > 0 and scored["motion_s"] > 0
                assert scored["calls"].count(MODES[mode]) == 1
                transfer = pad if mode == "plan" else first["target"]
                assert [transfer, None] in scored["positions"]
                assert backend.telemetry()["relay"]["verified"]
                values = row(
                    {
                        **scored,
                        "agent": "loopback",
                        "model": "test",
                        "seed": 7,
                        "client": {"exit": 0},
                        "mode": mode,
                        "level": "brief",
                        "initial": initial,
                        "prompt": instruction(mode, "brief"),
                        "elapsed_s": 1,
                    }
                )
                assert values["shortest"] is (mode == "goal")
                assert values["handoff"] == transfer
                assert values["path_m"] == round(distances(initial)[transfer], 6)
                assert values["run_id"] == reply["run_id"]
    finally:
        await fleet.close()


def test_cases_are_matched_and_prompts_do_not_contain_a_solution():
    cases = schedule(20261215, 4)
    assert cases == schedule(20261215, 4)
    pairs = {(seed, block) for seed, block, _, _ in cases}
    assert len(pairs) == 4 and sum(block for _, block in pairs) == 2
    assert len(cases) == len(set(cases)) == 24
    for mode, tool in MODES.items():
        levels = [instruction(mode, level) for level in ("brief", "guided", "detailed")]
        assert len(levels[0]) < len(levels[1]) < len(levels[2])
        assert (
            instruction(mode, "cost") == levels[0] + " Minimize total straight-line carry distance."
        )
        for prompt in levels:
            assert tool in prompt and not any(
                k in prompt for k in ("atlas", "nova", "south", "middle")
            )


@pytest.mark.parametrize("agent", ["codex", "claude", "agy"])
def test_benchmark_uses_temporary_client_settings(agent, tmp_path):
    url = "http://127.0.0.1:19234/mcp"
    cmd = command(agent, "example", url, "test goal", tmp_path)
    assert cmd[0] == agent and "test goal" in cmd
    assert not any("dangerously" in part for part in cmd)
    settings = (
        (tmp_path / ".agents/mcp_config.json").read_text() if agent == "agy" else " ".join(cmd)
    )
    assert url in settings and "relaylab" in settings
    usage = {"output_tokens": 42}
    if agent == "codex":
        raw = "\n".join(
            json.dumps(line)
            for line in (
                {"type": "item.completed", "item": {"type": "mcp_tool_call", "text": "secret"}},
                {"type": "item.completed", "item": {"type": "agent_message", "text": "ok"}},
                {"type": "turn.completed", "usage": usage},
            )
        )
    else:
        raw = json.dumps(
            {
                "result" if agent == "claude" else "response": "ok",
                "usage": usage,
                "credential": "private",
            }
        )
    assert response(agent, raw) == ("ok", usage)


@pytest.mark.parametrize("agent,model", [("codex", "gpt-6.3-astra"), ("claude", "claude-opus-5-5")])
def test_benchmark_effort_is_per_invocation(agent, model, tmp_path):
    args = (agent, model, "http://127.0.0.1:19234/mcp", "plan", tmp_path)
    for effort in ("max", "medium"):
        cmd = command(*args, **({"effort": "max"} if effort == "max" else {}))
        if agent == "codex":
            assert cmd[cmd.index("-m") + 1] == model
            assert f'model_reasoning_effort="{effort}"' in cmd
        else:
            assert cmd[cmd.index("--model") + 1] == model
            assert cmd[cmd.index("--effort") + 1] == effort


def test_reject_unsupported_effort(tmp_path):
    with pytest.raises(ValueError, match="Antigravity"):
        command("agy", "example", "unused", "plan", tmp_path, effort="max")


@pytest.mark.parametrize(
    "flags",
    [
        ["--mcp-control", "plan", "--backend", "sim"],
        ["--seed", "-1"],
        ["--seed", str(2**31)],
        ["--speed", "nan"],
        ["--port", "66000"],
    ],
)
def test_cli_reports_invalid_arguments_before_simulation(flags, monkeypatch, capsys):
    monkeypatch.setattr(sys, "argv", ["rharness", *flags])
    with pytest.raises(SystemExit) as exc:
        main()
    assert exc.value.code == 2
    assert "error:" in capsys.readouterr().err


def test_handoff_distance_excludes_blocked_and_unreachable_stations():
    world = {
        "parcel": {"at": "a"},
        "destination": "d",
        "stations": [
            {"id": name, "xyz": pos, "reachable_by": reach, "blocked": blocked}
            for name, pos, reach, blocked in [
                ("a", [0, 0], ["x"], False),
                ("d", [6, 0], ["y"], False),
                ("b", [3, 0], ["x", "y"], True),
                ("c", [1, 0], ["x"], False),
                ("e", [3, 4], ["x", "y"], False),
            ]
        ],
    }
    assert distances(world) == {"e": 10}
