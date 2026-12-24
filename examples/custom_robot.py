"""Your own robot in one file. No ROS, no simulator: replace the marked lines with your driver.

    python -m rharness --backend examples.custom_robot:CartBackend --site examples/site.json

Add ``--backend sim`` to put the cart in one fleet with the simulated robots.
"""

import asyncio
from math import hypot

from rharness.contracts import Manifest, Result, Skill

PLACES = {"dock": (0.0, 0.0), "store": (6.0, 0.0), "press": (6.0, 4.0)}

CART = Manifest(
    id="cart_1",
    hardware="Example cart",
    policy="Straight-line driving",
    skills=[
        Skill(
            name="go_to",
            description="Drive to a named place and stay there.",
            params_schema={
                "type": "object",
                "properties": {"place": {"type": "string", "enum": list(PLACES)}},
                "required": ["place"],
                "additionalProperties": False,
            },
            zone_param="place",  # The harness keeps this place exclusive while the cart uses it.
            nominal_duration_s=5.0,
        )
    ],
)


class CartBackend:
    name = "cart"

    def __init__(self, speed_mps: float = 1.5) -> None:
        self.speed = speed_mps
        self.x, self.y = PLACES["dock"]

    async def start(self, fleet) -> None:
        self.fleet = fleet
        self.report()
        self.heartbeat = asyncio.create_task(self._heartbeat())

    async def close(self) -> None:
        self.heartbeat.cancel()
        await asyncio.gather(self.heartbeat, return_exceptions=True)

    def report(self) -> None:
        here = [
            name for name, spot in PLACES.items() if hypot(self.x - spot[0], self.y - spot[1]) < 0.5
        ]
        self.fleet.register(CART)  # Repeating this keeps the robot online.
        self.fleet.observe("cart_1", pose=[self.x, self.y, 0.0], occupied_zones=here)

    async def _heartbeat(self) -> None:
        while True:
            self.report()
            await asyncio.sleep(0.5)

    async def execute(self, robot, skill, params, timeout_s, feedback, cancel) -> Result:
        """Return only once the robot is standing still, whether it finished or was cancelled."""
        goal_x, goal_y = PLACES[params["place"]]
        start = hypot(goal_x - self.x, goal_y - self.y)
        while (left := hypot(goal_x - self.x, goal_y - self.y)) > 0.01:
            if cancel.is_set():
                return Result(success=False, summary="Stopped on request")
            step = min(self.speed * 0.05, left)  # Replace: command your motors here.
            self.x += (goal_x - self.x) / left * step
            self.y += (goal_y - self.y) / left * step
            feedback(1 - left / start, f"{left:.1f} m to {params['place']}")
            self.report()
            await asyncio.sleep(0.05)
        self.report()
        return Result(
            success=True, summary=f"At {params['place']}", data={"x": self.x, "y": self.y}
        )
