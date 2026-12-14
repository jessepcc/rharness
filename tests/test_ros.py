"""Cancellation bridge regressions that can run without ROS libraries."""

import asyncio
from concurrent.futures import Future
from types import SimpleNamespace

import pytest

from rharness import ros
from rharness.contracts import StopUnconfirmed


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
                    result=SimpleNamespace(success=False, summary="Cancelled", image_uri=""),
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


async def test_manifest_validation_and_sensors():
    import io
    import json
    import time

    from PIL import Image

    from rharness.fleet import Fleet
    from rharness.sim import ARM, MANIFESTS

    backend = ros.RosBackend()
    fleet = Fleet(backend)
    backend._loop = asyncio.get_running_loop()
    backend._fleet = fleet
    manifest = {**MANIFESTS[ARM].model_dump(), "heartbeat_unix_s": time.time(), "status": "ready"}
    for bad in (
        {"id": "other"},
        {"hardware": "physical"},
        {"status": "error"},
        {"heartbeat_unix_s": 0},
    ):
        backend._on_manifest(ARM, SimpleNamespace(data=json.dumps(manifest | bad)))
    await asyncio.sleep(0)
    assert not fleet.robots
    backend._on_manifest(ARM, SimpleNamespace(data=json.dumps(manifest)))
    await asyncio.sleep(0)
    assert fleet.robots[ARM].online

    backend._on_joints(ARM, SimpleNamespace(name=["a"], position=[1.0]))
    backend._on_joints(ARM, SimpleNamespace(name=["a"], position=[float("nan")]))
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
    backend._on_image(ARM, frame)
    await asyncio.sleep(0)
    assert fleet.robots[ARM].pose == [1, 2, 0]
    assert fleet.robots[ARM].joints == {"a": 1}
    image = Image.open(io.BytesIO(fleet.snapshot(ARM, ros.CAMERA_NAME)))
    assert image.size == (2, 1) and image.getpixel((1, 0))[0] > 200


async def test_no_ros_goal_sent_without_discovery():
    backend = ros.RosBackend()
    client = _Client()
    backend._clients["arm_01"] = client
    result = await backend.execute("arm_01", "sort_blocks", {}, 1, lambda *_: None, asyncio.Event())
    assert not result.success
    assert not client.sent.is_set()
