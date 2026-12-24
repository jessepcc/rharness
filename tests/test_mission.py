"""The whole mission over MCP, as an outside agent runs it."""

import json

import pytest

from benchmarks.policy import solve
from benchmarks.server import serve_asgi
from rharness.api import create_app
from rharness.client import connect
from rharness.fleet import Fleet
from rharness.sim.backend import SimBackend

# In incident 0 the strongest robot reading and the fixed instruments both point elsewhere.
SEEDS = [0, 21]


@pytest.mark.parametrize("seed", SEEDS)
async def test_the_reference_policy_isolates_the_leak_over_mcp(seed):
    backend = SimBackend(seed=seed, speed=20)
    fleet = Fleet(backend, grace_s=4)
    async with serve_asgi(create_app(fleet), on_shutdown=fleet.begin_shutdown) as url:
        async with connect(url + "/mcp") as client:
            report = await solve(client)
            answers = [json.dumps(result.structuredContent) for _, _, result in client.history]
        incident, score = backend._scene.incident, backend._scene.score()
    assert report == {"blamed": incident.leak_section, "failures": {}}
    assert score["isolated"] and score["others_supplied"] and score["exposure_s"] < 0.5
    # The console's ground truth never reaches the agent.
    for answer in answers:
        for secret in (
            "leak_section",
            "leak_m3h",
            '"mission"',
            '"seed"',
            "exposure_s",
            "released_m3",
        ):
            assert secret not in answer
