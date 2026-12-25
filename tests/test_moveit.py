"""The MoveIt backend with a stand-in arm, so these tests need no ROS."""

import asyncio
import math
from concurrent.futures import Future
from pathlib import Path
from types import SimpleNamespace

import pytest
from fakes import settled
from pydantic import ValidationError

from rharness import moveit
from rharness.contracts import Plan, Task
from rharness.fleet import Fleet
from rharness.moveit import ArmSettings, MoveItBackend, read_group, resolve

URDF = """<robot name="r">
  <joint name="lift" type="prismatic"><parent link="base"/><child link="l1"/></joint>
  <joint name="turn" type="revolute"><parent link="l1"/><child link="l2"/></joint>
  <joint name="weld" type="fixed"><parent link="l2"/><child link="tool"/></joint>
  <joint name="finger" type="prismatic"><parent link="tool"/><child link="f1"/></joint>
  <joint name="finger_2" type="prismatic">
    <parent link="tool"/><child link="f2"/><mimic joint="finger"/></joint>
</robot>"""
SRDF = """<robot name="r">
  <group name="arm"><chain base_link="base" tip_link="tool"/></group>
  <group name="hand"><link name="f1"/><joint name="finger_2"/></group>
  <group name="all"><group name="arm"/><group name="hand"/></group>
  <group_state name="folded" group="arm">
    <joint name="lift" value="0"/><joint name="turn" value="0"/></group_state>
  <group_state name="open" group="hand"><joint name="finger" value="0.04"/></group_state>
</robot>"""
ARM = {
    "id": "arm_1",
    "hardware": "Test arm",
    "group": "arm",
    "speed": 0.5,
    "approach_planner": "pilz/LIN",
    "gripper": {"action": "/hand/grip", "open": 0.04, "closed": 0.0, "max_effort": 5},
    "stations": {
        "home_1": {"at": "folded"},
        "tray_a": {"approach": {"lift": 0.3, "turn": 1}, "at": {"lift": 0.1, "turn": 1}},
        "tray_b": {"approach": {"lift": 0.3, "turn": -1}, "at": {"lift": 0.1, "turn": -1}},
    },
}
SUCCEEDED, CANCELED, ABORTED = 4, 5, 6


class Codes:
    SUCCESS, PLANNING_FAILED, PREEMPTED = 1, -1, -7
    SLOT_TYPES = ([],)  # Real ROS messages have this too.


def done(value):
    future = Future()
    future.set_result(value)
    return future


class Client:
    """One action server. ``behave(goal, handle)`` returns the status and result."""

    def __init__(self, behave):
        self.behave, self.goals, self.ready, self.accepts = behave, [], True, True

    def server_is_ready(self):
        return self.ready

    def send_goal_async(self, goal):
        self.goals.append(goal)
        handle = SimpleNamespace(accepted=self.accepts, cancelled=asyncio.Event())
        handle.cancel_goal_async = handle.cancelled.set
        result = Future()
        handle.get_result_async = lambda: result

        async def run():
            status, value = await self.behave(goal, handle)
            result.set_result(SimpleNamespace(status=status, result=value))

        if self.accepts:
            self.running = asyncio.create_task(run())
        return done(handle)


class Rig(MoveItBackend):
    """The backend wired to a stand-in arm that moves 0.1 every 10 ms."""

    def __init__(self, settings=ARM, joints=None):
        super().__init__([ArmSettings.model_validate(settings)])
        self.arm = next(iter(self._arms.values()))
        self.joints = joints or {"lift": 0.0, "turn": 0.0}
        self.log, self.step, self.stalled = [], 0.1, False
        self.code, self.lies, self.runaway = Codes.SUCCESS, False, False
        self.parameters = {
            "robot_description_semantic": SRDF,
            "default_planning_pipeline": "ompl",
            "ompl.response_adapters": ["other", moveit.VALIDATOR],
            "pilz.response_adapters": [moveit.VALIDATOR],
        }

    async def start(self, fleet):
        self._fleet, self._loop = fleet, asyncio.get_running_loop()
        plain = SimpleNamespace(Goal=SimpleNamespace, Request=SimpleNamespace)
        self._ros = SimpleNamespace(
            GetParameters=plain,
            GoalStatus=SimpleNamespace(STATUS_SUCCEEDED=SUCCEEDED),
            GripperCommand=plain,
            MoveGroup=plain,
            MoveItErrorCodes=Codes,
            **dict.fromkeys(
                (
                    "Constraints GripperTarget JointConstraint MotionPlanRequest PlanningOptions "
                    "PlanningScene RobotState"
                ).split(),
                SimpleNamespace,
            ),
        )
        self.arm.mover, self.arm.gripper = Client(self.drive), Client(self.grip)
        self.arm.parameters = SimpleNamespace(call_async=self.parameter)
        self.arm.urdf = URDF
        self.sensing = asyncio.create_task(self.sense())
        self._tasks = [asyncio.create_task(self._tend(self.arm)), self.sensing]

    def parameter(self, request):
        value = self.parameters.get(request.names[0])
        if value is None:
            return done(SimpleNamespace(values=[]))
        text, texts = (value, []) if isinstance(value, str) else ("", value)
        found = SimpleNamespace(string_value=text, string_array_value=texts)
        return done(SimpleNamespace(values=[found]))

    async def sense(self):
        belt = 0.0
        while True:
            belt += 1  # Another device on the same topic, which never stops.
            names, positions = zip(*self.joints.items(), ("belt", belt), strict=True)
            self._on_joints(self.arm, SimpleNamespace(name=names, position=positions))
            await asyncio.sleep(0.01)

    async def drive(self, goal, handle):
        target = {
            c.joint_name: c.position for c in goal.request.goal_constraints[0].joint_constraints
        }
        self.log.append(target)

        def outcome(status, code):
            return status, SimpleNamespace(error_code=SimpleNamespace(val=code, message=""))

        if self.lies or self.code != Codes.SUCCESS:
            return outcome(SUCCEEDED if self.lies else ABORTED, self.code)
        while self.joints != target:
            if handle.cancelled.is_set() and not self.runaway:
                return outcome(CANCELED, Codes.PREEMPTED)
            for joint, value in target.items():
                gap = value - self.joints[joint]
                self.joints[joint] += max(-self.step, min(self.step, gap))
                if abs(gap) <= self.step:
                    self.joints[joint] = value
            if handle.cancelled.is_set():
                self.runaway_task = asyncio.create_task(self.keep_turning())
                return outcome(CANCELED, Codes.PREEMPTED)
            await asyncio.sleep(0.01)
        return outcome(SUCCEEDED, Codes.SUCCESS)

    async def keep_turning(self):
        for _ in range(200):
            self.joints["turn"] += 0.01
            await asyncio.sleep(0.01)

    async def grip(self, goal, handle):
        self.log.append(goal.command.position)
        closing = goal.command.position == 0
        stalled = self.stalled and closing
        return (ABORTED if stalled else SUCCEEDED), SimpleNamespace(
            position=0.02 if stalled else goal.command.position,
            stalled=stalled,
            reached_goal=not stalled,
        )


@pytest.fixture(autouse=True)
def quick(monkeypatch):
    monkeypatch.setattr(moveit, "HEARTBEAT_S", 0.02)
    monkeypatch.setattr(moveit, "STOP_S", 0.6)
    monkeypatch.setattr(moveit, "STILL_S", 0.03)


@pytest.fixture
async def bench():
    fleets = []

    async def build(rig=None):
        rig = rig or Rig()
        fleet = Fleet(rig, grace_s=1)
        await fleet.start()
        fleets.append(fleet)
        return rig, fleet

    yield build
    for fleet in fleets:
        await fleet.close()


async def online(fleet, robot="arm_1"):
    async with asyncio.timeout(2):
        while robot not in fleet.robots:  # noqa: ASYNC110 - the arm registers itself soon
            await asyncio.sleep(0.01)
    return fleet.robots[robot]


async def do(fleet, skill, station):
    task = Task(id="go", robot="arm_1", skill=skill, params={"station": station})
    return fleet.dispatch(Plan(goal="test", tasks=[task]))


async def finish(fleet, skill, station):
    run = await settled(fleet, await do(fleet, skill, station))
    return run.jobs["go"]


A_ABOVE, A_IN = {"lift": 0.3, "turn": 1}, {"lift": 0.1, "turn": 1}
B_ABOVE, B_IN = {"lift": 0.3, "turn": -1}, {"lift": 0.1, "turn": -1}


async def test_an_arm_picks_and_places_through_the_approach(bench):
    rig, fleet = await bench()
    rig.stalled = True
    robot = await online(fleet)
    assert {s.name for s in robot.manifest.skills} == {"move_to", "pick", "place"}
    assert robot.manifest.skill("pick").possible_zones() == {"tray_a", "tray_b"}

    job = await finish(fleet, "pick", "tray_a")
    assert job.status == "succeeded" and "stopped on something" in job.message
    assert rig.log == [A_ABOVE, 0.04, A_IN, 0.0, A_ABOVE]
    # The controller aborted because the fingers met the part. For a pick, that is success.
    assert job.data["gripper"] == {"position": 0.02, "stalled": True, "reached_goal": False}
    assert job.data["joints"] == A_ABOVE and robot.occupied_zones == {"tray_a"}

    rig.log.clear()
    job = await finish(fleet, "place", "tray_b")
    assert job.status == "succeeded" and rig.log == [B_ABOVE, B_IN, 0.04, B_ABOVE]
    assert robot.occupied_zones == {"tray_b"}

    # Slower, and with its own planner, between the approach and the tray.
    travel, reach = (rig.arm.mover.goals[i].request for i in (0, 1))
    assert travel.start_state.is_diff and travel.pipeline_id == travel.planner_id == ""
    assert (travel.max_velocity_scaling_factor, reach.max_velocity_scaling_factor) == (0.5, 0.1)
    assert (reach.pipeline_id, reach.planner_id) == ("pilz", "LIN")


async def test_an_empty_grip_is_reported(bench):
    rig, fleet = await bench()
    await online(fleet)
    job = await finish(fleet, "pick", "tray_a")
    assert "without meeting anything" in job.message and not job.data["gripper"]["stalled"]


async def test_a_cancelled_arm_is_measured_to_be_still(bench):
    rig, fleet = await bench()
    robot = await online(fleet)
    rig.step = 0.005
    run = await do(fleet, "pick", "tray_a")
    await asyncio.sleep(0.2)
    fleet.cancel(run.id)
    await settled(fleet, run)
    assert run.status == "cancelled" and not fleet.quarantine
    assert 0 < rig.joints["turn"] < 1
    # It stopped between two stations, so it may still be in either.
    assert robot.occupied_zones == {"home_1", "tray_a"}


async def test_an_arm_that_moves_after_a_confirmed_cancel_is_quarantined(bench):
    rig, fleet = await bench()
    await online(fleet)
    rig.step, rig.runaway = 0.005, True
    run = await do(fleet, "pick", "tray_a")
    await asyncio.sleep(0.2)
    fleet.cancel(run.id)
    await settled(fleet, run)
    assert "arm_1" in fleet.quarantine and "do not show" in run.jobs["go"].message


async def test_silence_from_the_action_server_is_not_a_stop(bench):
    rig, fleet = await bench()
    await online(fleet)

    async def never(goal, handle):
        await asyncio.Event().wait()

    rig.arm.mover.behave = never
    run = await do(fleet, "move_to", "tray_a")
    await asyncio.sleep(0.05)
    fleet.cancel(run.id)
    await settled(fleet, run)
    assert "arm_1" in fleet.quarantine
    rig.arm.mover.running.cancel()


@pytest.mark.parametrize(
    ("setup", "reason"),
    [
        ({"code": Codes.PLANNING_FAILED}, "MoveIt reported planning failed"),
        ({"lies": True}, "reported success, but a joint is 1.00 from its target"),
    ],
)
async def test_a_failed_move_ends_the_skill(bench, setup, reason):
    rig, fleet = await bench()
    await online(fleet)
    vars(rig).update(setup)
    job = await finish(fleet, "pick", "tray_a")
    assert job.status == "failed" and reason in job.message and not fleet.quarantine
    assert rig.log == [A_ABOVE]


async def test_a_refused_goal_fails(bench):
    rig, fleet = await bench()
    await online(fleet)
    rig.arm.mover.accepts = False
    job = await finish(fleet, "move_to", "tray_a")
    assert job.status == "failed" and "refused" in job.message


async def test_an_arm_left_inside_a_station_backs_out_first(bench):
    rig, fleet = await bench(Rig(joints=dict(A_IN)))
    robot = await online(fleet)
    assert robot.occupied_zones == {"tray_a"}
    assert (await finish(fleet, "move_to", "home_1")).status == "succeeded"
    assert rig.log == [A_ABOVE, {"lift": 0, "turn": 0}]
    assert robot.occupied_zones == {"home_1"}


async def test_an_arm_in_an_unknown_place_holds_every_station(bench):
    rig, fleet = await bench(Rig(joints={"lift": 0.5, "turn": 2.0}))
    robot = await online(fleet)
    assert robot.occupied_zones == {"home_1", "tray_a", "tray_b"}
    await finish(fleet, "move_to", "home_1")
    assert robot.occupied_zones == {"home_1"}
    # Somebody moves the arm by hand.
    rig.joints["turn"] = 0.5
    await asyncio.sleep(0.1)
    assert robot.occupied_zones == {"home_1", "tray_a", "tray_b"}


async def test_the_console_says_what_a_missing_arm_waits_for(bench):
    rig = Rig()
    rig._tend_start = rig.start

    async def start(fleet):
        await rig._tend_start(fleet)
        rig.arm.mover.ready = False

    rig.start = start
    _, fleet = await bench(rig)
    await asyncio.sleep(0.1)
    assert not fleet.robots
    assert "no MoveIt at /move_action" in fleet.events[-1]["message"]
    rig.arm.mover.ready = True
    await online(fleet)
    rig.sensing.cancel()  # The joint readings stop.
    rig.arm.heard -= moveit.JOINTS_MAX_AGE_S
    await asyncio.sleep(0.05)
    assert "no fresh joint positions" in fleet.events[-1]["message"]
    seen = fleet.robots["arm_1"].last_seen
    result = await rig.execute(
        "arm_1", "move_to", {"station": "tray_a"}, 5, lambda *_: None, asyncio.Event()
    )
    assert not result.success and "not ready" in result.summary
    assert fleet.robots["arm_1"].last_seen == seen


@pytest.mark.parametrize(
    ("changes", "reason"),
    [
        ({"pilz.response_adapters": []}, "'pilz' is missing or does not check its paths"),
        ({"ompl.response_adapters": None}, "'ompl' is missing or does not check its paths"),
        ({"default_planning_pipeline": None}, "names no default pipeline"),
        ({"robot_description_semantic": None}, "no robot_description_semantic"),
        ({"robot_description_semantic": "<robot"}, "bad description"),
    ],
)
async def test_an_arm_whose_planner_ignores_collisions_stays_offline(bench, changes, reason):
    rig = Rig()
    rig.parameters |= changes
    _, fleet = await bench(rig)
    await asyncio.sleep(0.1)
    assert not fleet.robots and reason in fleet.events[-1]["message"]


def test_the_joints_of_a_group_come_from_the_robot_description():
    joints, states = read_group(URDF, SRDF, "arm")
    assert joints == {"lift": "prismatic", "turn": "revolute"} and states == {
        "folded": {"lift": 0, "turn": 0}
    }
    assert read_group(URDF, SRDF, "all")[0].keys() == {"lift", "turn", "finger"}
    with pytest.raises(ValueError, match="no group 'leg'. It has all, arm, hand"):
        read_group(URDF, SRDF, "leg")


@pytest.mark.parametrize(
    ("position", "problem"),
    [
        ("resting", "no named state 'resting'. It has folded"),
        ({"lift": 0.1}, "no value for turn"),
        ({"lift": 0.1, "turn": 0, "wrist": 0}, "wrist not in arm"),
    ],
)
def test_a_station_must_place_every_joint(position, problem):
    settings = ArmSettings.model_validate(
        {**ARM, "stations": {"spot": {"at": position}}, "gripper": None}
    )
    with pytest.raises(ValueError, match=problem):
        resolve(settings, *read_group(URDF, SRDF, "arm"))


def test_only_a_continuous_joint_can_be_whole_turns_away():
    arm = moveit._Arm(None, None, types={"rail": "prismatic", "wrist": "continuous"})
    arm.joints = {"rail": 0.0, "wrist": 0.0, "belt": 9.0}
    assert arm.away({"rail": 0.0, "wrist": math.tau}) == pytest.approx(0)
    assert arm.away({"rail": math.tau, "wrist": 0.0}) == pytest.approx(math.tau)


def test_settings_are_checked_before_ros_starts():
    with pytest.raises(ValidationError, match="station with an approach"):
        ArmSettings.model_validate({**ARM, "stations": {"home_1": {"at": "folded"}}})
    with pytest.raises(ValidationError):
        ArmSettings.model_validate({**ARM, "speed": 1.5})
    one = ArmSettings.model_validate(ARM)
    with pytest.raises(ValueError, match="own namespace"):
        MoveItBackend([one, one.model_copy(update={"id": "arm_2"})])
    without = ArmSettings.model_validate({**ARM, "gripper": None}).manifest()
    assert [s.name for s in without.skills] == ["move_to"]


def test_the_example_arm_loads():
    path = Path(__file__).parents[1] / "examples" / "panda_arm.json"
    assert set(MoveItBackend.from_files([path])._arms) == {"arm_1"}
