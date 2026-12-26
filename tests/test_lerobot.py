"""The LeRobot backend with a stand-in arm, so these tests need no hardware and no LeRobot."""

import asyncio
import json
import math
import sys
import time
from pathlib import Path
from types import ModuleType, SimpleNamespace

import pytest
from fakes import settled
from pydantic import ValidationError

from rharness import __main__ as cli
from rharness import lerobot, stations
from rharness.contracts import Plan, Task
from rharness.fleet import Fleet
from rharness.lerobot import ArmSettings, Driver, LeRobotBackend
from rharness.mcp_server import create_mcp

EXAMPLES = Path(__file__).parents[1] / "examples"
HOME = {"pan": 0.0, "lift": 0.0}
A_ABOVE, A_IN = {"pan": 30.0, "lift": 0.0}, {"pan": 30.0, "lift": -15.0}
B_ABOVE, B_IN = {"pan": -30.0, "lift": 0.0}, {"pan": -30.0, "lift": -15.0}
ARM = {
    "id": "arm_1",
    "hardware": "Test arm",
    "robot": {"type": "so101_follower", "port": "/dev/ttyACM0", "id": "white"},
    "speed": 90,
    "approach_speed": 60,
    "gripper": {"open": 60, "closed": 44, "speed": 200},
    "stations": {
        "home_1": {"at": HOME},
        "tray_a": {"approach": A_ABOVE, "at": A_IN},
        "tray_b": {"approach": B_ABOVE, "at": B_IN},
    },
}


class Bus:
    """Servos that pull towards their goal, sag under load and stop at whatever is in the way.

    Like an SO-101's, they switch on when they get a goal. One outside their calibrated range is
    cut, and makes them report an error.
    """

    model_resolution_table = {"servo": 4096}

    def __init__(self, joints):
        self.motors = {
            joint: SimpleNamespace(
                model="servo",
                norm_mode=SimpleNamespace(value="range_0_100" if joint == "gripper" else "degrees"),
            )
            for joint in joints
        }
        self.at, self.goal = dict(joints), dict.fromkeys(joints, 0.0)
        self.on = dict.fromkeys(joints, 0)
        self.sag, self.walls = {}, {}  # How far short they stop, and what they cannot pass.
        self.rate = 400.0  # Units per second.
        self.flagged = False
        self.log, self.connected, self.broken, self.silent = [], False, None, set()
        self.then = time.monotonic()

    def settle(self):
        now = time.monotonic()
        reach, self.then = self.rate * (now - self.then), now
        for joint, on in self.on.items():
            if on:
                gap = self.goal[joint] - self.sag.get(joint, 0) - self.at[joint]
                low, high = self.walls.get(joint, (-999, 999))
                there = self.at[joint] + max(-reach, min(reach, gap))
                self.at[joint] = max(low, min(high, there))

    def check(self):
        if not self.connected:
            raise ConnectionError("not connected")
        if self.broken:
            raise self.broken

    def connect(self):
        if self.broken:
            raise self.broken
        self.connected = True

    def disconnect(self, disable_torque=True):
        self.log.append(("disconnect", disable_torque))
        self.connected = False
        if disable_torque:
            self.on = dict.fromkeys(self.on, 0)

    def sync_read(self, name, motors=None, normalize=True, num_retry=0):
        self.check()
        self.settle()
        values = {"Torque_Enable": self.on, "Present_Position": self.at, "Goal_Position": self.goal}
        found = {motor: values[name][motor] for motor in motors or self.on}
        if normalize or name == "Torque_Enable":
            return found
        return {joint: round(at / self.unit(joint)) + 2048 for joint, at in found.items()}

    def unit(self, joint):
        return 100 / 2047 if joint == "gripper" else 360 / 4095

    def sync_write(self, name, values, normalize=True):
        self.check()
        self.settle()
        self.log.append((name, dict(values)))
        if name == "Torque_Enable":
            self.on.update(values)
        else:
            self.aim({joint: (raw - 2048) * self.unit(joint) for joint, raw in values.items()})
            self.on.update(dict.fromkeys(values, 1))

    def aim(self, goal):
        for joint, value in goal.items():
            limit = 100 if joint == "gripper" else 1024 * self.unit(joint) + 0.01
            self.flagged = self.flagged or abs(value) > limit
            self.goal[joint] = max(-limit, min(limit, value))

    def enable_torque(self, motors=None):
        self.log.append(("on", dict(self.goal)))
        self.on.update(dict.fromkeys(motors or self.on, 1))

    def read(self, name, motor):
        if motor in self.silent:
            raise ConnectionError(f"No response from motor '{motor}'")
        return self.sync_read(name)[motor]


class Robot:
    """The part of LeRobot's Robot that the backend uses."""

    calibration_fpath, is_calibrated = "/calibration/white.json", True

    def __init__(self, at=HOME, gripper=50.0):
        self.bus = Bus({**at, "gripper": gripper})
        self.commands, self.limits, self.reading = [], {}, {}
        self.action_features = {f"{joint}.pos": float for joint in self.bus.at}
        half = SimpleNamespace(range_min=1024, range_max=3072)  # From -90 to 90 degrees.
        self.calibration = {**dict.fromkeys(self.bus.at, half)}
        self.calibration["gripper"] = SimpleNamespace(range_min=2048, range_max=4095)

    def connect(self, calibrate=True):
        assert not calibrate, "calibration asks questions on the terminal"
        self.bus.connect()
        self.configure()

    def configure(self):
        if self.bus.flagged:
            raise RuntimeError("Failed to write 'Torque_Enable' on id_=2 with '0' after 1 tries.")
        self.bus.log.append(("off", None))
        self.bus.enable_torque()

    def get_observation(self):
        found = {f"{joint}.pos": at for joint, at in self.bus.sync_read("Present_Position").items()}
        return {**found, **self.reading, "camera": object()}

    def send_action(self, action):
        self.bus.check()
        sent = {}
        for name, value in action.items():
            low, high = self.limits.get(name.removesuffix(".pos"), (-999, 999))
            sent[name] = max(low, min(high, value))
        self.bus.settle()
        self.bus.aim({name.removesuffix(".pos"): value for name, value in sent.items()})
        self.commands.append((time.monotonic(), dict(self.bus.goal), dict(self.bus.at)))
        return sent

    def disconnect(self):
        self.bus.disconnect(False)

    def visited(self):
        """The commands where the arm turned to another joint or direction, rounded."""
        turns, before = [], None
        for (_, one, _), (_, two, _) in zip(self.commands, self.commands[1:], strict=False):
            way = {j: math.copysign(1, two[j] - one[j]) for j in one if abs(two[j] - one[j]) > 1e-9}
            if way and before and way != before:
                turns.append({j: round(v) for j, v in one.items()})
            before = way or before
        return [*turns, {j: round(v) for j, v in self.commands[-1][1].items()}]


@pytest.fixture(autouse=True)
def quick(monkeypatch):
    monkeypatch.setattr(stations, "HEARTBEAT_S", 0.02)
    monkeypatch.setattr(stations, "STOP_S", 0.6)
    monkeypatch.setattr(stations, "STILL_S", 0.03)
    monkeypatch.setattr(stations, "JOINTS_MAX_AGE_S", 0.2)
    monkeypatch.setattr(lerobot, "TICK_S", 0.005)
    monkeypatch.setattr(lerobot, "LOST_S", 0.2)
    monkeypatch.setattr(lerobot, "BLOCKED_S", 0.1)
    monkeypatch.setattr(lerobot, "GRIP_BLOCKED_S", 0.05)


@pytest.fixture
async def bench(monkeypatch):
    fleets = []

    async def build(robot=None, settings=ARM, **changes):
        robot = robot or Robot()
        monkeypatch.setattr(Driver, "build", lambda self: robot)
        backend = LeRobotBackend([ArmSettings.model_validate({**settings, **changes})])
        fleet = Fleet(backend, grace_s=1)
        fleets.append(fleet)
        await fleet.start()
        return robot, fleet

    yield build
    for fleet in fleets:
        await fleet.close()


async def eventually(predicate, timeout_s=3):
    async with asyncio.timeout(timeout_s):
        while not predicate():  # noqa: ASYNC110 - polls the arm and the fleet
            await asyncio.sleep(0.005)


async def online(fleet, robot="arm_1"):
    await eventually(lambda: robot in fleet.robots and fleet.robots[robot].online)
    return fleet.robots[robot]


def do(fleet, skill, station):
    task = Task(id="go", robot="arm_1", skill=skill, params={"station": station})
    return fleet.dispatch(Plan(goal="test", tasks=[task]))


async def finish(fleet, skill, station):
    return (await settled(fleet, do(fleet, skill, station))).jobs["go"]


def near(measured, expected, within=1.0):
    return all(abs(measured[joint] - value) <= within for joint, value in expected.items())


async def test_an_arm_picks_and_places_through_the_approach(bench):
    arm, fleet = await bench()
    robot = await online(fleet)
    assert {s.name for s in robot.manifest.skills} == {"move_to", "pick", "place"}
    assert "Nothing avoids obstacles" in robot.manifest.skill("move_to").description
    arm.bus.walls["gripper"] = (52, 100)  # A part between the fingers.

    job = await finish(fleet, "pick", "tray_a")
    assert job.status == "succeeded" and "stopped on something" in job.message
    assert job.data["gripper"] == {"position": 52, "stalled": True, "reached_goal": False}
    # It holds the part with a light squeeze, not with all that the servo has.
    assert arm.bus.goal["gripper"] == pytest.approx(51.5)
    assert near(job.data["joints"], A_ABOVE) and robot.occupied_zones == {"tray_a"}
    path = [(step["pan"], step["lift"], step["gripper"]) for step in arm.visited()]
    assert path[0] == (30, 0, 50) and (30, 0, 60) in path and path[-1] == (30, 0, 52)
    assert path.index((30, 0, 60)) < next(i for i, step in enumerate(path) if step[1] == -15)

    job = await finish(fleet, "place", "tray_b")
    assert job.status == "succeeded" and near(arm.bus.at, {**B_ABOVE, "gripper": 60})
    assert robot.occupied_zones == {"tray_b"}


async def test_an_empty_grip_is_reported(bench):
    arm, fleet = await bench()
    await online(fleet)
    job = await finish(fleet, "pick", "tray_a")
    assert "without meeting anything" in job.message and not job.data["gripper"]["stalled"]
    assert arm.bus.goal["gripper"] == 44


async def test_an_arm_is_led_in_small_steps_and_never_far_ahead(bench):
    arm, fleet = await bench()
    await online(fleet)
    arm.bus.rate = 60  # Slower than it is told to go.
    assert (await finish(fleet, "move_to", "tray_a")).status == "succeeded"
    pairs = zip(arm.commands, arm.commands[1:], strict=False)
    steps = [abs(two[1]["pan"] - one[1]["pan"]) for one, two in pairs]
    assert max(steps) <= 90 * 2 * lerobot.TICK_S + 1e-6
    assert max(abs(goal["pan"] - at["pan"]) for _, goal, at in arm.commands) <= lerobot.LEAD + 1


async def test_a_sagging_arm_is_corrected_until_it_is_there(bench):
    arm, fleet = await bench()
    arm.bus.sag["lift"] = 4.0  # As measured on the elbow of an SO-101.
    await online(fleet)
    job = await finish(fleet, "move_to", "tray_a")
    assert job.status == "succeeded" and near(arm.bus.at, A_ABOVE)
    assert arm.bus.goal["lift"] == pytest.approx(4, abs=1)
    # The correction is limited, and an arm that is not there has not arrived.
    arm.bus.sag["lift"] = 12.0
    job = await finish(fleet, "move_to", "tray_b")
    assert job.status == "failed" and "lift is 4" in job.message and not fleet.quarantine


async def test_a_cancelled_arm_is_held_where_it_is_measured(bench):
    arm, fleet = await bench()
    robot = await online(fleet)
    arm.bus.walls["gripper"] = (52, 100)
    await finish(fleet, "pick", "tray_a")
    run = do(fleet, "move_to", "tray_b")
    await eventually(lambda: arm.bus.at["pan"] < 5)
    # The target stays reserved until the arm arrives, and so does the place it left.
    assert {"tray_a", "tray_b"} <= fleet.zone_holders().keys()
    fleet.cancel(run.id)
    await settled(fleet, run)
    assert run.status == "cancelled" and not fleet.quarantine
    assert -25 < arm.bus.at["pan"] < 5 and abs(arm.bus.goal["pan"] - arm.bus.at["pan"]) < 1
    assert arm.bus.goal["gripper"] == pytest.approx(51.5)  # It did not drop the part.
    assert robot.occupied_zones == {"tray_a", "tray_b"}


async def test_an_arm_that_keeps_moving_is_quarantined(bench):
    arm, fleet = await bench()
    await online(fleet)
    run = do(fleet, "move_to", "tray_a")
    await eventually(lambda: arm.bus.at["pan"] > 5)
    arm.send_action = lambda action: action  # The motors no longer listen,
    arm.bus.goal["pan"], arm.bus.rate = 900, 90  # and run away.
    fleet.cancel(run.id)
    await settled(fleet, run)
    assert "arm_1" in fleet.quarantine and "do not show" in run.jobs["go"].message


@pytest.mark.parametrize("cancel", [True, False])
async def test_an_arm_without_readings_is_quarantined(bench, cancel):
    arm, fleet = await bench()
    await online(fleet)
    run = do(fleet, "move_to", "tray_a")
    await eventually(lambda: arm.bus.at["pan"] > 5)
    arm.reading["pan.pos"] = math.nan
    await asyncio.sleep(0.05)
    led = arm.bus.goal["pan"]
    if cancel:
        fleet.cancel(run.id)
    await settled(fleet, run)
    assert fleet.quarantine == {"arm_1": ("home_1", "tray_a")}
    assert "no usable reading from pan" in run.jobs["go"].message
    # It was not led on blindly, nor held at a place that is no number.
    assert max(goal["pan"] for _, goal, _ in arm.commands) == led
    assert all(math.isfinite(goal["pan"]) for _, goal, _ in arm.commands)


async def test_a_lost_reading_now_and_then_does_not_matter(bench):
    arm, fleet = await bench()
    await online(fleet)
    observe, count = arm.get_observation, iter(range(10**6))

    def flaky():
        if next(count) % 4 == 0:
            raise ConnectionError("Incorrect status packet!")
        return observe()

    arm.get_observation = flaky
    assert (await finish(fleet, "move_to", "tray_a")).status == "succeeded"
    arm.get_observation = observe
    assert (await finish(fleet, "move_to", "tray_b")).status == "succeeded"
    assert not fleet.quarantine


async def test_an_arm_that_meets_something_stops_and_lets_go(bench):
    arm, fleet = await bench()
    robot = await online(fleet)
    arm.bus.walls["pan"] = (-999, 12)
    job = await finish(fleet, "pick", "tray_a")
    assert job.status == "failed" and "pan is held 1" in job.message
    assert "something may be in the way" in job.message and not fleet.quarantine
    assert max(goal["pan"] for _, goal, _ in arm.commands) <= 12 + lerobot.LEAD + 1
    assert arm.bus.goal["pan"] == pytest.approx(12, abs=0.5)
    assert robot.occupied_zones == {"home_1", "tray_a"}
    # Back at a station, it holds only that one.
    await finish(fleet, "move_to", "home_1")
    assert robot.occupied_zones == {"home_1"}


async def test_an_arm_does_not_lean_on_what_it_reaches_into(bench):
    """A finger came down on a brick. The arm pressed harder and fell when the brick slipped."""
    arm, fleet = await bench()
    robot = await online(fleet)
    arm.bus.walls["lift"] = (-9, 999)
    job = await finish(fleet, "pick", "tray_a")
    assert job.status == "failed" and "Reaching into tray_a failed" in job.message
    assert "lift is 6" in job.message and "something may be in the way" in job.message
    assert min(goal["lift"] for _, goal, _ in arm.commands) >= -15 - lerobot.LEAN - 0.01
    assert arm.bus.goal["lift"] == pytest.approx(-9, abs=0.5)  # It stopped pushing.
    assert arm.bus.goal["gripper"] == pytest.approx(60)  # And it did not close on nothing.
    arm.bus.walls.clear()
    assert (await finish(fleet, "move_to", "home_1")).status == "succeeded"
    assert robot.occupied_zones == {"home_1"} and not fleet.quarantine


async def test_a_sagging_arm_may_reach_in_and_lift_out(bench):
    """Joint friction holds an SO-101 up on the way down, but not on the way up."""
    arm, fleet = await bench()
    await online(fleet)
    move = arm.send_action

    def rub(action):
        up = action["lift.pos"] > arm.bus.goal["lift"]
        arm.bus.sag["lift"] = 5.0 if up else 0.0
        return move(action)

    arm.send_action = rub
    job = await finish(fleet, "place", "tray_a")
    assert job.status == "succeeded" and near(arm.bus.at, A_ABOVE)


async def test_lerobots_own_limits_are_named(bench):
    arm, fleet = await bench()
    await online(fleet)
    arm.limits["pan"] = (-5, 5)
    job = await finish(fleet, "move_to", "tray_a")
    assert job.status == "failed" and "The arm's own limits hold back pan" in job.message


async def test_a_gripper_that_jams_shut_is_not_open(bench):
    arm, fleet = await bench(Robot(gripper=44.0))
    await online(fleet)
    arm.bus.walls["gripper"] = (0, 46)
    job = await finish(fleet, "pick", "tray_a")
    assert job.status == "failed" and "Opening the gripper failed" in job.message
    # Closed fingers would hit the part, so the arm did not reach in.
    assert min(goal["lift"] for _, goal, _ in arm.commands) > -1
    assert arm.bus.goal["gripper"] == pytest.approx(46, abs=0.5)  # It stopped pushing.


@pytest.mark.parametrize(("lift", "zones"), [(-15, {"tray_a"}), (-7, {*ARM["stations"]})])
async def test_an_arm_left_inside_a_station_backs_out_first(bench, lift, zones):
    arm, fleet = await bench(Robot(at={"pan": 30.0, "lift": lift}))
    robot = await online(fleet)
    assert robot.occupied_zones == zones
    assert (await finish(fleet, "move_to", "home_1")).status == "succeeded"
    turned = next(goal for _, goal, _ in arm.commands if goal["pan"] < 28)
    assert turned["lift"] > -2 and robot.occupied_zones == {"home_1"}


async def test_the_first_move_from_an_unknown_place_is_slow(bench):
    arm, fleet = await bench(Robot(at={"pan": 60.0, "lift": 40.0}), approach_speed=45)
    robot = await online(fleet)
    assert robot.occupied_zones == {"home_1", "tray_a", "tray_b"}
    began = time.monotonic()
    await finish(fleet, "move_to", "home_1")
    assert time.monotonic() - began > 60 / 45 * 0.9
    assert robot.occupied_zones == {"home_1"}


async def test_a_lost_arm_keeps_its_zones_and_is_not_let_go(bench):
    arm, fleet = await bench()
    robot = await online(fleet)
    fleet.heartbeat_s = 0.1
    await finish(fleet, "move_to", "tray_a")
    arm.bus.log.clear()
    arm.bus.broken = ConnectionError("There is no status packet!\n" * 40)
    await eventually(lambda: not robot.online)
    assert fleet.zone_holders()["tray_a"] == {"arm_1"}
    warnings = [e["message"] for e in fleet.events if "not ready" in e["message"]]
    assert "no joint readings on /dev/ttyACM0" in warnings[0] and len(warnings[0]) < 400
    arm.bus.broken = None
    await eventually(lambda: robot.online)
    # Still up, because nothing switched its motors off.
    assert {entry for entry in arm.bus.log if entry[0] != "disconnect"} == set()
    assert {on for name, on in arm.bus.log} == {False} and near(arm.bus.at, A_ABOVE)


async def test_a_raised_arm_is_not_let_go_when_rharness_starts(bench):
    arm = Robot(at=A_ABOVE)
    arm.bus.on, arm.bus.goal = dict.fromkeys(arm.bus.on, 1), dict(arm.bus.at)
    _, fleet = await bench(arm)
    await online(fleet)
    assert arm.bus.log == [] and not arm.commands


async def test_a_limp_arm_does_not_jump_to_an_old_goal(bench):
    arm = Robot(at=A_ABOVE)
    arm.bus.goal["pan"] = -80.0
    _, fleet = await bench(arm)
    await online(fleet)
    assert [name for name, _ in arm.bus.log] == ["Goal_Position", "off", "on"]
    assert near(arm.bus.log[-1][1], {**A_ABOVE, "gripper": 50.0}, 0.1)
    assert near(arm.bus.at, A_ABOVE, 0.1)


async def test_motors_that_keep_an_old_goal_are_not_switched_on(bench):
    arm = Robot()
    arm.bus.goal["pan"] = -175.0  # As an SO-101 has after a power cut.
    aim, arm.bus.aim = arm.bus.aim, lambda goal: None
    _, fleet = await bench(arm)
    await eventually(lambda: any("would jump" in e["message"] for e in fleet.events))
    assert not fleet.robots and not any(arm.bus.on.values())
    arm.bus.aim = aim
    await online(fleet)


async def test_an_arm_parked_just_outside_its_range_comes_online(bench):
    arm, fleet = await bench(Robot(at={"pan": 0.0, "lift": 94.0}))
    robot = await online(fleet)
    assert near(arm.bus.goal, {"lift": 90}, 0.1) and robot.occupied_zones == {*ARM["stations"]}
    assert (await finish(fleet, "move_to", "home_1")).status == "succeeded"


async def test_a_motor_is_never_asked_to_leave_its_range(bench):
    edge = {"edge": {"at": {"pan": 0.0, "lift": 88.0}}}
    arm, fleet = await bench(stations={**ARM["stations"], **edge})
    await online(fleet)
    arm.bus.sag["lift"] = 6.0
    job = (await settled(fleet, do(fleet, "move_to", "edge"))).jobs["go"]
    assert job.status == "failed" and "The arm's own limits hold back lift" in job.message
    assert not arm.bus.flagged


async def test_an_arm_that_fails_to_set_up_is_let_go_and_set_up_again(bench):
    arm = Robot()
    configure = arm.configure

    def interrupted():
        arm.bus.on["pan"] = 0
        raise RuntimeError("Failed to write 'Torque_Enable' on id_=2 with '0' after 1 tries.")

    arm.configure = interrupted
    _, fleet = await bench(arm)
    await eventually(lambda: any("Failed to write" in e["message"] for e in fleet.events))
    assert not fleet.robots and not any(arm.bus.on.values())
    arm.configure = configure
    await online(fleet)
    assert arm.bus.log[-2][0] == "off" and all(arm.bus.on.values())


async def test_an_uncalibrated_arm_stays_offline(bench):
    arm = Robot()
    arm.is_calibrated = False
    _, fleet = await bench(arm)
    await eventually(lambda: any("Run lerobot-calibrate" in e["message"] for e in fleet.events))
    assert not fleet.robots and not any(arm.bus.on.values())


async def test_a_silent_can_motor_is_not_an_arm_standing_still(bench):
    """LeRobot reports the last known position of such a motor over and over."""
    driver = {"type": "openarm_follower", "port": "can0", "id": "left"}
    arm, fleet = await bench(robot=None, settings={**ARM, "robot": driver})
    await online(fleet)
    run = do(fleet, "move_to", "tray_a")
    await eventually(lambda: arm.bus.at["pan"] > 5)
    arm.bus.silent.add("pan")
    fleet.cancel(run.id)
    await settled(fleet, run)
    assert "arm_1" in fleet.quarantine and "No response from motor" in run.jobs["go"].message
    # Connecting again would let go of it.
    arm.bus.silent.clear()
    arm.bus.broken = ConnectionError("gone")
    await eventually(lambda: any("Support the arm" in e["message"] for e in fleet.events))


async def test_ctrl_c_stops_an_arm_that_an_agent_waits_for(bench):
    arm, fleet = await bench()
    await online(fleet)
    call = {"robot": "arm_1", "skill": "move_to", "params": {"station": "tray_a"}, "wait": True}
    waiting = asyncio.create_task(create_mcp(fleet).call_tool("dispatch_skill", call))
    await eventually(lambda: arm.bus.at["pan"] > 5)
    fleet.begin_shutdown()
    result = (await asyncio.wait_for(waiting, timeout=2)).structuredContent
    assert result["status"] == "cancelled" and arm.bus.at["pan"] < 25 and not fleet.quarantine
    await fleet.close()
    assert arm.bus.log[-1] == ("disconnect", False)  # It keeps holding itself up.


async def test_joints_are_checked_before_anything_connects(bench):
    arm = Robot()
    arm.action_features["wrist.pos"] = float
    with pytest.raises(ValueError, match="arm_1: no value for wrist"):
        await bench(arm)
    del arm.action_features["wrist.pos"], arm.action_features["lift.pos"]
    with pytest.raises(ValueError, match="lift not in so101_follower"):
        await bench(arm)
    arm.action_features["pan.torque"] = float
    with pytest.raises(ValueError, match="also expects pan.torque"):
        await bench(arm)
    assert not arm.bus.connected and not arm.bus.log


@pytest.mark.parametrize(
    ("changes", "reason"),
    [
        ({"stations": {"home_1": {"at": {"pan": 0, "lift": 98.5}}}, "gripper": None}, "from -89.9"),
        ({"gripper": {"open": 120, "closed": 44}}, "gripper only goes from 0.0 to 100.0"),
    ],
)
async def test_positions_the_motors_cannot_reach_are_refused(bench, changes, reason):
    arm = Robot()
    if changes["gripper"] is None:
        del arm.action_features["gripper.pos"]
    with pytest.raises(ValueError, match=reason):
        await bench(arm, **changes)
    assert not arm.bus.connected


def arm_with(**changes):
    return ArmSettings.model_validate({**ARM, **changes})


@pytest.mark.parametrize(
    ("changes", "reason"),
    [
        ({"speed": 120}, "less than or equal to 90"),
        ({"tolerance": 3}, "less than or equal to 2.5"),
        ({"stations": {"home_1": {"at": HOME}}}, "station with an approach"),
        ({"robot": {**ARM["robot"], "type": "lekiwi"}}, "so101_follower"),
        ({"robot": {**ARM["robot"], "options": {"cameras": {}}}}, "does not use cameras"),
        ({"gripper": {"open": 5, "closed": 5}}, "different open and closed"),
        ({"gripper": {**ARM["gripper"], "joint": "lift"}}, "leave it out of stations"),
        ({"stations": {"a": {"at": HOME, "approach": {"pan": 9}}}}, "lift is not in every"),
        ({"stations": {"a": {"at": HOME, "approach": {**HOME, "pan": 2}}}}, "a and its approach"),
        (
            {"gripper": None, "stations": {"a": {"at": HOME}, "b": {"at": {**HOME, "pan": 3}}}},
            "a and b are within 3",
        ),
        ({"stations": {"a": {"at": {"pan": math.nan, "lift": 0}}}}, "finite number"),
    ],
)
def test_settings_are_checked_first(changes, reason):
    with pytest.raises(ValidationError, match=reason):
        arm_with(**changes)


def test_two_arms_share_nothing(tmp_path):
    def pair(**driver):
        other = {**ARM["robot"], "port": "/dev/ttyACM1", "id": "black", **driver}
        return LeRobotBackend([arm_with(), arm_with(id="arm_2", robot=other)])

    assert set(pair()._arms) == {"arm_1", "arm_2"}
    # The gripper is on the same port as its arm, so this covers it too.
    with pytest.raises(ValueError, match="own port"):
        pair(port="/dev/ttyACM0")
    with pytest.raises(ValueError, match="names the calibration"):
        pair(id="white")
    with pytest.raises(ValueError, match="own id"):
        LeRobotBackend([arm_with(), arm_with()])
    link = tmp_path / "by-id"
    link.symlink_to("/dev/ttyACM0")
    with pytest.raises(ValueError, match="own port"):
        pair(port=str(link))
    ports = [Driver(type="koch_follower", port=f"/dev/{k}.usb1", id="a") for k in ("tty", "cu")]
    assert ports[0].device() == ports[1].device()


def test_lerobot_is_needed_only_to_build_the_arm(monkeypatch):
    monkeypatch.setitem(sys.modules, "lerobot", None)
    backend = LeRobotBackend([arm_with()])
    with pytest.raises(RuntimeError, match="needs LeRobot with support for your motors"):
        backend._arms["arm_1"].settings.robot.build()


def test_the_settings_reach_lerobot(monkeypatch):
    seen = {}

    class ParsingError(Exception):
        pass

    def decode(kind, options):
        if "turbo" in options:
            raise ParsingError("The fields `turbo` are not valid")
        seen.update(options, kind=kind)

    draccus = ModuleType("draccus")
    draccus.decode, draccus.ParsingError = decode, ParsingError
    monkeypatch.setitem(sys.modules, "draccus", draccus)
    robots = ModuleType("lerobot.robots")
    robots.RobotConfig = SimpleNamespace(get_choice_class=lambda kind: kind)
    robots.make_robot_from_config = lambda made: robot
    for name in ("lerobot", "lerobot.robots", "lerobot.robots.koch_follower"):
        monkeypatch.setitem(sys.modules, name, robots)
    robot, driver = Robot(), {"type": "koch_follower", "port": "/dev/x", "id": "k"}
    assert Driver(**driver, options={"use_degrees": False}).build() is robot
    assert seen == {
        "kind": "koch_follower",
        "port": "/dev/x",
        "id": "k",
        "disable_torque_on_disconnect": False,
        "use_degrees": False,
    }
    with pytest.raises(ValueError, match="LeRobot refused robot.options.*turbo"):
        Driver(**driver, options={"turbo": True}).build()
    robot.calibration = {}
    with pytest.raises(ValueError, match="lerobot-calibrate --robot.type=koch_follower"):
        Driver(**driver).build()


def test_teaching_prints_the_joints_and_moves_nothing(monkeypatch, tmp_path, capsys):
    arm = Robot(at={"pan": 30.0, "lift": 98.5})
    monkeypatch.setattr(Driver, "build", lambda self: arm)
    path = tmp_path / "arm.json"
    path.write_text(json.dumps({"robot": ARM["robot"]}))  # There are no stations yet.
    answers = iter(["", KeyboardInterrupt])

    def ask(prompt):
        if (answer := next(answers)) is KeyboardInterrupt:
            raise answer
        return answer

    with pytest.raises(KeyboardInterrupt):
        lerobot.teach(path, ask)
    shown, warning = capsys.readouterr().out.splitlines()
    assert json.loads(shown) == {"pan": 30.0, "lift": 98.5, "gripper": 50.0}
    assert "cannot reach this: lift only goes from -89.9 to 89.9" in warning
    assert arm.bus.log == [("disconnect", False)] and not arm.commands


def test_the_command_line_tells_the_arms_apart(monkeypatch, capsys):
    moveit, so101 = EXAMPLES / "panda_arm.json", EXAMPLES / "so101_arm.json"
    assert [cli.arm_kind(path) for path in (moveit, so101)] == ["moveit", "lerobot"]
    args = SimpleNamespace(arm=[moveit, so101])
    assert set(cli.load_backend("lerobot", args)._arms) == {"arm_1"}
    monkeypatch.setattr(
        sys, "argv", ["rharness", "--backend", "moveit", "--arm", str(moveit), "--arm", str(so101)]
    )
    with pytest.raises(SystemExit):
        cli.main()
    assert "needs --backend lerobot" in capsys.readouterr().err
