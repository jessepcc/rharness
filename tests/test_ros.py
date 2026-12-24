"""Dynamic discovery, entity ingestion and cancellation tests without ROS libraries."""

import asyncio
import io
import json
import time
from concurrent.futures import Future
from types import SimpleNamespace

import pytest
from PIL import Image

from rharness import ros
from rharness.contracts import Manifest, Skill, StopUnconfirmed
from rharness.fleet import Fleet
from rharness.sensors import SensorSource
from rharness.site import Interlock, Site, Zone


class _Goal:
    accepted = True

    def __init__(self, confirm_stop):
        self.result = Future()
        self.cancel_requests = 0
        self.confirm_stop = confirm_stop

    def get_result_async(self):
        return self.result

    def cancel_goal_async(self):
        self.cancel_requests += 1
        if self.confirm_stop:
            self.result.set_result(
                SimpleNamespace(
                    status=5,
                    result=SimpleNamespace(
                        success=False, summary="Cancelled", data_json="", image_jpeg=b""
                    ),
                )
            )


class _Client:
    def __init__(self):
        self.sent = asyncio.Event()
        self.acceptance = Future()

    def server_is_ready(self):
        return True

    def send_goal_async(self, request, feedback_callback):
        self.sent.set()
        return self.acceptance


def _manifest(robot="ur5_left", hardware="UR5e", cameras=("wrist_cam",)):
    return Manifest(
        id=robot,
        policy="external_controller",
        hardware=hardware,
        cameras=list(cameras),
        skills=[
            Skill(
                name="pick",
                description="Pick an item from the station.",
                params_schema={
                    "type": "object",
                    "properties": {},
                    "additionalProperties": False,
                },
                zones=["cell_a"],
            )
        ],
    )


@pytest.mark.parametrize("confirm_stop", [True, False])
async def test_cancel_goal_even_when_ros_accepts_after_cancel(monkeypatch, confirm_stop):
    monkeypatch.setattr(ros, "_CANCEL_GRACE_S", 0.1)
    backend = ros.RosBackend()
    client = _Client()
    backend._clients["arm_01"] = client
    backend._heard_at["arm_01"] = asyncio.get_running_loop().time()
    backend._action = SimpleNamespace(Goal=SimpleNamespace)
    backend._goal_status = SimpleNamespace(STATUS_SUCCEEDED=4, STATUS_CANCELED=5, STATUS_ABORTED=6)
    cancel = asyncio.Event()
    action = asyncio.create_task(
        backend.execute(
            "arm_01",
            "sort_blocks",
            {},
            5.0,
            lambda *_: None,
            cancel,
        )
    )
    await asyncio.wait_for(client.sent.wait(), timeout=1)
    cancel.set()
    await asyncio.sleep(0)
    goal = _Goal(confirm_stop)
    client.acceptance.set_result(goal)
    if confirm_stop:
        result = await action
        assert not result.success
        assert result.summary == "Cancelled"
    else:
        with pytest.raises(StopUnconfirmed):
            await action
    assert goal.cancel_requests == 1


async def test_dynamic_discovery_attaches_arbitrary_robots_and_cameras():
    topics = [
        ("/ur5_left/s1_manifest", ["std_msgs/msg/String"]),
        ("/mobile_07/s1_manifest", ["std_msgs/msg/String"]),
        ("/bad-name/s1_manifest", ["std_msgs/msg/String"]),
        ("/wrong_type/s1_manifest", ["std_msgs/msg/Int32"]),
        ("/unrelated/topic", ["std_msgs/msg/String"]),
    ]
    created_subs = []
    destroyed_subs = []
    created_clients = []

    class FakeNode:
        def get_topic_names_and_types(self):
            return topics

        def create_subscription(self, msg_type, topic, cb, qos):
            sub = SimpleNamespace(topic=topic, cb=cb, qos=qos)
            created_subs.append(sub)
            return sub

        def destroy_subscription(self, sub):
            destroyed_subs.append(sub.topic)

    backend = ros.RosBackend()
    backend._node = FakeNode()
    backend._action_client_cls = lambda node, action, name: (
        created_clients.append(name) or SimpleNamespace(name=name, destroy=lambda: None)
    )
    backend._action = object()
    backend._msg_string = object()
    backend._msg_joint = object()
    backend._msg_image = object()
    backend._qos_manifest = object()
    backend._qos_sensor = object()
    backend._loop = asyncio.get_running_loop()
    backend._fleet = Fleet(backend)

    backend._discover_robots()
    assert backend._attached == {"ur5_left", "mobile_07"}
    assert set(created_clients) == {"/ur5_left/execute_skill", "/mobile_07/execute_skill"}
    # Rediscovery is idempotent.
    backend._discover_robots()
    assert len(created_clients) == 2

    # Non-MuJoCo hardware and custom cameras are accepted dynamically.
    m = _manifest("ur5_left", hardware="UR5e", cameras=("wrist_cam", "overhead"))
    payload = {
        **m.model_dump(),
        "heartbeat_unix_s": time.time(),
        "status": "ready",
        "occupied_zones": ["cell_a"],
    }
    backend._on_manifest("ur5_left", SimpleNamespace(data=json.dumps(payload)))
    await asyncio.sleep(0)
    assert backend._fleet.robots["ur5_left"].online
    assert backend._fleet.robots["ur5_left"].manifest.hardware == "UR5e"
    assert backend._fleet.robots["ur5_left"].occupied_zones == frozenset({"cell_a"})
    assert {s.topic for s in created_subs if "image_raw" in s.topic} == {
        "/ur5_left/wrist_cam/image_raw",
        "/ur5_left/overhead/image_raw",
    }

    # Removing a camera destroys its subscription and subscribes to the replacement.
    m2 = _manifest("ur5_left", hardware="UR5e", cameras=("wrist_cam",))
    payload2 = {**m2.model_dump(), "heartbeat_unix_s": time.time(), "status": "ready"}
    backend._on_manifest("ur5_left", SimpleNamespace(data=json.dumps(payload2)))
    assert "/ur5_left/overhead/image_raw" in destroyed_subs

    # Allow-list filter works when explicitly configured.
    filtered = ros.RosBackend(allowed_robots={"only_one"}, allowed_hardware={"UR5e"})
    filtered._node = FakeNode()
    filtered._action_client_cls = lambda node, action, name: SimpleNamespace(
        name=name, destroy=lambda: None
    )
    filtered._action = filtered._msg_string = filtered._msg_joint = filtered._msg_image = object()
    filtered._qos_manifest = filtered._qos_sensor = object()
    filtered._loop = asyncio.get_running_loop()
    filtered._fleet = Fleet(filtered)
    filtered._discover_robots()
    assert filtered._attached == set()


async def test_manifest_validation_sensors_tf_and_entities():
    backend = ros.RosBackend(allowed_hardware={"MuJoCo"})
    fleet = Fleet(backend)
    backend._loop = asyncio.get_running_loop()
    backend._fleet = fleet
    m = _manifest("arm_01", hardware="MuJoCo", cameras=("wrist_cam",))
    manifest = {**m.model_dump(), "heartbeat_unix_s": time.time(), "status": "ready"}
    for bad in (
        {"id": "other"},
        {"hardware": "physical"},
        {"status": "error"},
        {"heartbeat_unix_s": 0},
        {"occupied_zones": ["bad zone!"]},
    ):
        backend._on_manifest("arm_01", SimpleNamespace(data=json.dumps(manifest | bad)))
    await asyncio.sleep(0)
    assert not fleet.robots

    backend._on_manifest("arm_01", SimpleNamespace(data=json.dumps(manifest)))
    await asyncio.sleep(0)
    assert fleet.robots["arm_01"].online

    backend._on_joints("arm_01", SimpleNamespace(name=["a"], position=[1.0]))
    backend._on_joints("arm_01", SimpleNamespace(name=["a"], position=[float("nan")]))
    transform = SimpleNamespace(
        header=SimpleNamespace(frame_id="world"),
        child_frame_id="arm_01/base_link",
        transform=SimpleNamespace(
            translation=SimpleNamespace(x=1, y=2), rotation=SimpleNamespace(x=0, y=0, z=0, w=1)
        ),
    )
    backend._on_tf(SimpleNamespace(transforms=[transform]))
    frame = SimpleNamespace(
        encoding="rgb8", width=2, height=1, step=8, data=bytes([240, 0, 0] * 2 + [0, 0])
    )
    backend._on_image("arm_01", "wrist_cam", frame)
    await asyncio.sleep(0)
    assert fleet.robots["arm_01"].pose == [1, 2, 0]
    assert fleet.robots["arm_01"].joints == {"a": 1}
    image = Image.open(io.BytesIO(fleet.snapshot("arm_01", "wrist_cam")))
    assert image.size == (2, 1) and image.getpixel((1, 0))[0] > 200

    # Valid entity list updates shared world state; malformed payloads are ignored.
    good_entities = [
        {
            "id": "pallet_1",
            "kind": "pallet",
            "label": "Inbound pallet",
            "zone": "cell_a",
            "pose": [1.0, 2.0, 0.0],
            "held_by": None,
            "attributes": {"weight_kg": 4.2},
        }
    ]
    backend._on_entities(SimpleNamespace(data=json.dumps({"not": "a list"})))
    backend._on_entities(SimpleNamespace(data=json.dumps([{"bad": True}])))
    backend._on_entities(SimpleNamespace(data=json.dumps(good_entities)))
    await asyncio.sleep(0)
    assert set(fleet.entities) == {"pallet_1"}
    assert fleet.entities["pallet_1"].kind == "pallet"


async def test_no_ros_goal_sent_without_discovery():
    backend = ros.RosBackend()
    client = _Client()
    backend._clients["arm_01"] = client
    result = await backend.execute("arm_01", "sort_blocks", {}, 1, lambda *_: None, asyncio.Event())
    assert not result.success
    assert not client.sent.is_set()


def _backend_with_fleet():
    backend = ros.RosBackend()
    backend._loop = asyncio.get_running_loop()
    backend._fleet = Fleet(backend)
    backend._msg_image = backend._qos_sensor = object()
    return backend, backend._fleet


async def test_a_site_and_its_readings_arrive_over_topics():
    backend, fleet = _backend_with_fleet()
    topics, destroyed = [], []
    backend._node = SimpleNamespace(
        create_subscription=lambda _type, topic, _cb, _qos: topics.append(topic) or topic,
        destroy_subscription=destroyed.append,
    )
    site = Site(
        name="Plant",
        zones=[Zone(id="cell_a", label="Cell A")],
        sensors=[
            SensorSource(id="gas_a", label="Gas in cell A", unit="%LEL"),
            SensorSource(id="cctv", kind="camera", label="Overview"),
        ],
        interlocks=[Interlock(zone="cell_a", sensors=["gas_a"], below=10)],
    )
    backend._on_site(SimpleNamespace(data="{"))
    backend._on_site(SimpleNamespace(data=site.model_dump_json()))
    await asyncio.sleep(0)
    assert topics == ["/rharness/sensors/cctv/image_raw"]
    assert "cell_a" in fleet.state()["entry"]

    readings = [
        {"id": "gas_a", "value": 3.0, "captured_at": time.time()},
        {"id": "unknown", "value": 1.0},
        {"id": "gas_a", "value": "high"},
        "not a reading",
    ]
    backend._on_readings(SimpleNamespace(data="not json"))
    backend._on_readings(SimpleNamespace(data=json.dumps(readings)))
    frame = SimpleNamespace(encoding="rgb8", width=2, height=1, step=6, data=bytes(6))
    backend._on_fixed_image("cctv", frame)
    await asyncio.sleep(0)
    assert fleet.sensors.read("gas_a").value == 3.0
    assert fleet.sensors.read("cctv").jpeg.startswith(b"\xff\xd8")

    # The latched site repeats. Reinstalling it would forget every reading.
    backend._on_site(SimpleNamespace(data=site.model_dump_json()))
    await asyncio.sleep(0)
    assert fleet.sensors.read("gas_a").value == 3.0

    bare = site.model_copy(update={"sensors": site.sensors[:1]})
    backend._on_site(SimpleNamespace(data=bare.model_dump_json()))
    assert destroyed == ["/rharness/sensors/cctv/image_raw"]


@pytest.mark.parametrize(
    ("text", "data"),
    [
        ('{"peak_lel": 12.5}', {"peak_lel": 12.5}),
        ("", {}),
        ("[1]", {}),
        ("{", {}),
        ('{"x": NaN}', {}),
    ],
)
def test_measurements_from_a_robot_are_checked_before_use(text, data):
    assert ros._to_data(text) == data
