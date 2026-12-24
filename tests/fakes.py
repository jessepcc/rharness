"""Two small robots, a plan and a hand-driven backend. No simulator, no timing races."""

import asyncio

from rharness.contracts import Manifest, Plan, Result, Skill, Task
from rharness.fleet import Fleet

ARM, ROVER = "arm_1", "rover_1"
MANIFESTS = {
    ARM: Manifest(
        id=ARM,
        policy="Test arm",
        hardware="Fake",
        cameras=["cam"],
        skills=[
            Skill(
                name="work",
                description="Work in the north zone.",
                params_schema={"type": "object", "additionalProperties": False},
                zones=["north"],
            )
        ],
    ),
    ROVER: Manifest(
        id=ROVER,
        policy="Test rover",
        hardware="Fake",
        cameras=["cam"],
        skills=[
            Skill(
                name="patrol",
                description="Patrol one zone.",
                params_schema={
                    "type": "object",
                    "properties": {"zone": {"type": "string", "enum": ["south", "north"]}},
                    "required": ["zone"],
                    "additionalProperties": False,
                },
                zone_param="zone",
            )
        ],
    ),
}

DEMO = Plan(
    goal="Work in the north, patrol both zones",
    tasks=[
        Task(id="north_work", robot=ARM, skill="work"),
        Task(id="south_patrol", robot=ROVER, skill="patrol", params={"zone": "south"}),
        Task(
            id="north_patrol",
            robot=ROVER,
            skill="patrol",
            params={"zone": "north"},
            depends_on=["north_work", "south_patrol"],
        ),
    ],
)


def single(robot=ARM, zone="north", **kwargs):
    """A one-task plan."""
    spec = Task(
        id="test",
        robot=robot,
        skill="work" if robot == ARM else "patrol",
        params={} if robot == ARM else {"zone": zone},
        **kwargs,
    )
    return Plan(goal="test", tasks=[spec])


class Controlled:
    """Resolve robot futures explicitly so the tests never depend on a racing motion."""

    def __init__(self):
        self.calls = asyncio.Queue()
        self.pending = {}

    async def start(self, fleet):
        self.fleet = fleet
        for manifest in MANIFESTS.values():
            fleet.register(manifest)

    async def close(self):
        pass

    async def execute(self, robot, skill, params, timeout_s, feedback, cancel):
        assert robot not in self.pending
        finished = asyncio.get_running_loop().create_future()
        self.pending[robot] = (finished, feedback, cancel)
        self.calls.put_nowait((robot, params.get("zone")))
        try:
            return await finished
        finally:
            del self.pending[robot]

    async def started(self):
        return await asyncio.wait_for(self.calls.get(), timeout=1)

    async def complete(self, robot, success=True, **result):
        async with asyncio.timeout(1):
            while robot not in self.pending:  # noqa: ASYNC110 - the fleet starts it soon
                await asyncio.sleep(0)
        self.pending[robot][0].set_result(Result(success=success, summary="done", **result))
        await asyncio.sleep(0)


async def settled(fleet: Fleet, run, timeout_s=5):
    """Wait until a run reaches a final state."""
    async with asyncio.timeout(timeout_s):
        while run.status == "running":
            await fleet.wait_for_update(fleet.revision)
    return run
