"""An example closed-loop Python policy for the calibrated apartment simulation."""

import argparse
import asyncio
import json
from io import BytesIO
from math import dist, hypot, radians, tan

from PIL import Image

# Fixed workcell geometry, in metres. The workpiece position comes from the image.
CAMERA_POSITION = (4.2, -0.78, 1.79)
CAMERA_XYZW = (-0.8311902488211156, -0.037892127294368534, 0.025261100929148676, 0.5541198730722863)
CAMERA_FOV_Y = 37
BLOCK_CENTER_Z = 0.835
PICK_RADIUS = 0.985
CYAN_BIN = (4.09, 1.517)
EXIT = (2.9, -1.1)


def _cyan_xy(jpeg: bytes) -> tuple[float, float]:
    """Find the cyan supply block and intersect its camera ray with the block plane."""
    with Image.open(BytesIO(jpeg)) as image:
        rgb = image.convert("RGB")
    width, height = rgb.size
    pixels = rgb.load()
    # Search the supply tray around the cyan slot, away from the matching bin.
    cyan = []
    for v in range(int(height * 0.42), int(height * 0.54)):
        for u in range(int(width * 0.12), int(width * 0.25)):
            red, green, blue = pixels[u, v]
            if green - red > 32 and blue - red > 32:
                cyan.append((u + 0.5, v + 0.5))
    if len(cyan) < width * height / 1800:
        raise RuntimeError("Cyan block was not detected in the supply tray")
    u = sum(point[0] for point in cyan) / len(cyan)
    v = sum(point[1] for point in cyan) / len(cyan)
    focal = height / (2 * tan(radians(CAMERA_FOV_Y) / 2))
    ray_x, ray_y = (u - width / 2) / focal, (v - height / 2) / focal

    # Rotate (right, down, forward) from the optical frame into the world frame.
    x, y, z, w = CAMERA_XYZW
    world_x = (1 - 2 * (y * y + z * z)) * ray_x + 2 * (x * y - z * w) * ray_y + 2 * (x * z + y * w)
    world_y = 2 * (x * y + z * w) * ray_x + (1 - 2 * (x * x + z * z)) * ray_y + 2 * (y * z - x * w)
    world_z = 2 * (x * z - y * w) * ray_x + 2 * (y * z + x * w) * ray_y + (1 - 2 * (x * x + y * y))
    depth = (BLOCK_CENTER_Z - CAMERA_POSITION[2]) / world_z
    return CAMERA_POSITION[0] + depth * world_x, CAMERA_POSITION[1] + depth * world_y


def _reachable_pick(estimate: tuple[float, float], origin: list[float]) -> tuple[float, float]:
    # Leave a small margin for image error at the outer edge of IK travel.
    dx, dy = estimate[0] - origin[0], estimate[1] - origin[1]
    radius = hypot(dx, dy)
    if radius <= PICK_RADIUS:
        return estimate
    scale = PICK_RADIUS / radius
    return origin[0] + dx * scale, origin[1] + dy * scale


def _robot(state: dict, *required: str) -> dict:
    matches = [
        robot
        for robot in state["robots"]
        if robot["online"] and set(required) <= {skill["name"] for skill in robot["skills"]}
    ]
    if len(matches) != 1:
        raise RuntimeError(f"Expected one available robot with {', '.join(required)}")
    return matches[0]


async def tidy(client, *, camera: str | None = None) -> dict:
    """Place the cyan block, park the arm, and sweep the desk with a separate robot.

    An optional independent camera must use the fixed bench calibration above.
    """
    state = await client.call("get_world_state")
    picker = _robot(state, "move_tool", "suction")
    if state["revision"] is None or picker["attached"]:
        raise RuntimeError("The desk policy needs an idle fleet and an empty gripper")
    arm = picker["id"]
    vacuum = _robot(state, "sweep")["id"]
    if arm == vacuum:
        raise RuntimeError("The arm and vacuum must be separate robots")
    actions = 0

    async def act(robot: str, skill: str, **params) -> dict:
        nonlocal state, actions
        result = await client.call(
            "dispatch_skill",
            robot=robot,
            skill=skill,
            params=params,
            expected_revision=state["revision"],
            wait=True,
        )
        state = result["world"]
        actions += 1
        return result

    async def move(
        robot: str, skill: str, target: tuple[float, float], *, attached: bool = False
    ) -> None:
        remaining = float("inf")
        for _ in range(6):
            result = await act(robot, skill, x=target[0], y=target[1])
            feedback = result["feedback"]
            if result["status"] != "succeeded":
                raise RuntimeError(f"{robot} {skill} {result['status']} at {target}")
            if robot == arm and feedback["attached"] != attached:
                raise RuntimeError("Unexpected suction state while moving the arm")
            if feedback["reached"]:
                return
            distance = dist(feedback["xy"], target)
            if feedback["steps"] <= 0 or distance >= remaining:
                raise RuntimeError(f"{robot} made no progress toward {target}")
            remaining = distance
        raise RuntimeError(f"{robot} exceeded the movement budget for {target}")

    if camera is None:
        frame = await client.image("get_snapshot", robot=arm)
    else:
        frame = await client.image("read_sensor", source_id=camera)
    estimate = _cyan_xy(frame)
    for attempt in range(2):
        await move(arm, "move_tool", _reachable_pick(estimate, picker["pose"]))
        result = await act(arm, "suction", enabled=True)
        feedback = result["feedback"]
        if feedback["attached"] and result["status"] == "succeeded":
            break
        measured_miss = (
            result["status"] == "failed"
            and feedback["steps"] == 1
            and not feedback["attached"]
            and state["revision"] is not None
        )
        if not measured_miss or attempt == 1:
            raise RuntimeError(f"Suction did not confirm the grasp ({result['status']})")
        # A recorded independent frame may repeat, so re-aim from the robot camera.
        updated = _cyan_xy(await client.image("get_snapshot", robot=arm))
        if dist(estimate, updated) < 0.005:
            raise RuntimeError("Suction missed and the new image did not identify a new aim point")
        estimate = updated

    await move(arm, "move_tool", CYAN_BIN, attached=True)
    release = await act(arm, "suction", enabled=False)
    if release["status"] != "succeeded" or release["feedback"]["attached"]:
        raise RuntimeError("Suction did not confirm the release")
    await move(arm, "move_tool", tuple(state["desk"]["park_xy"]))

    # Six lanes on the fixed work mat, with edges inside the brush footprint.
    left, right = 3.444, 4.646
    await move(vacuum, "sweep", EXIT)
    await move(vacuum, "sweep", (left, EXIT[1]))
    for row in range(6):
        y = -0.738 + row * 0.2672
        ends = (left, right) if row % 2 == 0 else (right, left)
        for x in ends:
            await move(vacuum, "sweep", (x, y))
    await move(vacuum, "sweep", (left, EXIT[1]))
    await move(vacuum, "sweep", EXIT)

    return {
        "arm": arm,
        "vacuum": vacuum,
        "pick_xy": estimate,
        "actions": actions,
        "observation": state,
    }


async def _run(url: str, camera: str | None) -> None:
    from rharness.client import connect

    async with connect(url) as client:
        print(json.dumps(await tidy(client, camera=camera), indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("url", help="Interactive simulation MCP endpoint ending in /mcp")
    parser.add_argument("--camera", help="Independent camera source using the arm calibration")
    options = parser.parse_args()
    asyncio.run(_run(options.url, options.camera))
