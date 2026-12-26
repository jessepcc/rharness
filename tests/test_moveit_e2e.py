"""The MoveIt backend against the real MoveIt and a simulated Panda. Needs a sourced ROS 2."""

import asyncio
import json
import os
import signal
import subprocess
import time
from pathlib import Path

import pytest

pytest.importorskip("rclpy")
pytest.importorskip("moveit_msgs.action")
pytest.importorskip("moveit_configs_utils")

from rharness.contracts import Plan, Task
from rharness.fleet import Fleet
from rharness.moveit import ArmSettings, MoveItBackend

EXAMPLES = Path(__file__).parents[1] / "examples"
EXAMPLE = json.loads((EXAMPLES / "panda_arm.json").read_text())


@pytest.fixture(scope="module", autouse=True)
def panda(tmp_path_factory):
    log = tmp_path_factory.mktemp("panda") / "launch.log"
    with pytest.MonkeyPatch.context() as env, log.open("w") as output:
        # Never reach a real arm: stay on this computer, in a domain of our own.
        env.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
        env.setenv("ROS_DOMAIN_ID", "82")
        process = subprocess.Popen(
            ["ros2", "launch", str(EXAMPLES / "panda.launch.py")],
            stdout=output,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        # MoveIt fails a goal that comes before it has found the arm's controllers.
        for _ in range(300):
            if log.read_text().count("Configured and activated") == 3:
                break
            time.sleep(0.1)
        time.sleep(1)
        yield process
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=15)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
    print(log.read_text()[-20000:])


async def eventually(predicate, timeout_s=10):
    async with asyncio.timeout(timeout_s):
        while not predicate():  # noqa: ASYNC110 - polls ROS and fleet state
            await asyncio.sleep(0.05)


@pytest.fixture
async def connect():
    fleets = []

    async def start(**changes):
        backend = MoveItBackend([ArmSettings.model_validate(EXAMPLE | changes)])
        fleet = Fleet(backend, grace_s=4)
        await fleet.start()
        fleets.append(fleet)
        return fleet

    yield start
    for fleet in fleets:
        await fleet.close()


def plan(*steps):
    tasks = [
        Task(
            id=f"step_{i}",
            robot="arm_1",
            skill=skill,
            params={"station": station},
            depends_on=[f"step_{i - 1}"] if i else [],
        )
        for i, (skill, station) in enumerate(steps)
    ]
    return Plan(goal="Test the arm", tasks=tasks)


async def ready(fleet):
    await eventually(lambda: "arm_1" in fleet.robots, timeout_s=45)
    return fleet.robots["arm_1"]


async def finished(fleet, *steps, timeout_s=60):
    run = fleet.dispatch(plan(*steps))
    await eventually(lambda: run.status != "running", timeout_s=timeout_s)
    return run


def said(run):
    return [f"{job.status}: {job.message}" for job in run.jobs.values()]


def near(robot, position, tolerance=0.02):
    return all(abs(robot.joints[j] - v) < tolerance for j, v in position.items())


async def test_a_part_moves_from_one_tray_to_the_other(connect):
    fleet = await connect(speed=0.6, approach_speed=0.2)
    robot = await ready(fleet)
    run = await finished(fleet, ("pick", "tray_a"), ("place", "tray_b"))
    assert run.status == "succeeded", said(run)
    assert near(robot, EXAMPLE["stations"]["tray_b"]["approach"])
    assert robot.joints["panda_finger_joint1"] == pytest.approx(0.035, abs=0.005)
    assert robot.occupied_zones == {"tray_b"}
    run = await finished(fleet, ("move_to", "arm_1_home"))
    assert run.status == "succeeded" and robot.occupied_zones == {"arm_1_home"}


@pytest.mark.parametrize("after_s", [0.0, 0.03, 1.5])
async def test_a_cancel_stops_the_arm(connect, after_s):
    """At once, while MoveIt plans, and in the middle of the move."""
    fleet = await connect()
    robot = await ready(fleet)
    run = fleet.dispatch(plan(("move_to", "tray_b")))
    await eventually(lambda: run.jobs["step_0"].status == "running")
    await asyncio.sleep(after_s)
    fleet.cancel(run.id)
    await eventually(lambda: run.status != "running")
    assert run.status == "cancelled" and not fleet.quarantine, said(run)
    before = dict(robot.joints)
    await asyncio.sleep(1)
    assert near(robot, before, 0.002)
    assert not near(robot, EXAMPLE["stations"]["tray_b"]["approach"])
    home = await finished(fleet, ("move_to", "arm_1_home"))
    assert home.status == "succeeded", said(home)


@pytest.fixture
def crate():
    """Put a crate in MoveIt's scene, or take it away with ``crate(None)``."""
    import rclpy
    from geometry_msgs.msg import Pose
    from moveit_msgs.msg import CollisionObject, PlanningScene
    from moveit_msgs.srv import ApplyPlanningScene
    from rclpy.executors import SingleThreadedExecutor
    from shape_msgs.msg import SolidPrimitive

    context = rclpy.context.Context()
    rclpy.init(context=context)
    node = rclpy.create_node("crates", context=context)
    executor = SingleThreadedExecutor(context=context)
    client = node.create_client(ApplyPlanningScene, "/apply_planning_scene")

    def put(centre):
        box = CollisionObject(id="crate", operation=CollisionObject.REMOVE)
        box.header.frame_id = "panda_link0"
        if centre:
            box.operation = CollisionObject.ADD
            box.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[0.2] * 3)]
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = centre
            box.primitive_poses = [pose]
        scene = PlanningScene(is_diff=True)
        scene.robot_state.is_diff = True
        scene.world.collision_objects = [box]
        assert client.wait_for_service(timeout_sec=5)
        future = client.call_async(ApplyPlanningScene.Request(scene=scene))
        rclpy.spin_until_future_complete(node, future, executor=executor, timeout_sec=5)
        assert future.result().success

    async def apply(centre):
        await asyncio.to_thread(put, centre)

    yield apply
    node.destroy_node()
    rclpy.shutdown(context=context)


async def test_an_arm_does_not_reach_into_an_obstacle(connect, crate):
    fleet = await connect(speed=0.6, approach_speed=0.2)
    robot = await ready(fleet)
    await crate((0.45, -0.3, 0.1))
    run = await finished(fleet, ("pick", "tray_a"))
    message = run.jobs["step_0"].message
    assert message.startswith("Reaching into tray_a failed: MoveIt reported"), said(run)
    assert "standing still" in message and not fleet.quarantine
    assert near(robot, EXAMPLE["stations"]["tray_a"]["approach"])
    await crate(None)
    run = await finished(fleet, ("pick", "tray_a"), ("move_to", "arm_1_home"))
    assert run.status == "succeeded", said(run)


async def test_an_obstacle_that_appears_in_the_path_stops_the_arm(connect, crate):
    fleet = await connect()
    robot = await ready(fleet)
    run = fleet.dispatch(plan(("move_to", "tray_b")))
    await eventually(lambda: run.jobs["step_0"].status == "running")
    await asyncio.sleep(1.5)
    await crate((0.45, 0.3, 0.3))
    await eventually(lambda: run.status != "running")
    print(run.jobs["step_0"].message)
    assert run.status == "failed" and not fleet.quarantine, said(run)
    assert not near(robot, EXAMPLE["stations"]["tray_b"]["approach"])
    await crate(None)
    run = await finished(fleet, ("move_to", "arm_1_home"))
    assert run.status == "succeeded", said(run)


async def test_a_station_without_every_joint_never_comes_online(connect):
    stations = {"spot": {"at": {"panda_joint1": 0.0}}}
    fleet = await connect(gripper=None, stations=stations)
    await eventually(lambda: any("no value for" in e["message"] for e in fleet.events), 45)
    assert not fleet.robots


async def test_a_stop_without_moveit_locks_the_arm(connect, panda):
    """Keep this last: it kills move_group in the middle of a move, which the controller finishes."""
    fleet = await connect()
    await ready(fleet)
    run = fleet.dispatch(plan(("move_to", "tray_b")))
    await eventually(lambda: run.jobs["step_0"].status == "running")
    await asyncio.sleep(1.5)
    # Only the one that this file launched. Another arm may run on this computer.
    ours = ["pkill", "-KILL", "--session", str(panda.pid), "-x", "move_group"]
    await asyncio.to_thread(subprocess.run, ours, check=True)
    fleet.cancel(run.id)
    await eventually(lambda: run.status != "running")
    assert "arm_1" in fleet.quarantine, said(run)
