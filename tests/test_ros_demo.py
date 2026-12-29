"""Start the ROS demo node on stand-in ROS libraries, so its fleet interface cannot drift."""

import importlib
import json
import sys
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

pytest.importorskip("mujoco")

PACKAGE = Path(__file__).parents[1] / "ros2/src/rharness_demo"
ROS_MODULES = (
    "rclpy",
    "rclpy.action",
    "rclpy.callback_groups",
    "rclpy.executors",
    "rclpy.node",
    "rclpy.qos",
    "rclpy.signals",
    "geometry_msgs.msg",
    "rharness_interfaces.action",
    "sensor_msgs.msg",
    "std_msgs.msg",
    "tf2_ros",
)


class _Node:
    """The few node services the demo uses, recording what each topic was sent."""

    def __init__(self, name):
        self.sent = {}

    def declare_parameter(self, name, default):
        return SimpleNamespace(value=5 if name == "seed" else default)

    def create_publisher(self, kind, topic, qos):
        return SimpleNamespace(publish=self.sent.setdefault(topic, []).append)

    def get_clock(self):
        return MagicMock()


async def test_demo_node_accepts_every_report_the_simulator_makes(monkeypatch):
    for name in ROS_MODULES:
        monkeypatch.setitem(sys.modules, name, MagicMock())
    sys.modules["rclpy.node"].Node = _Node
    sys.modules["std_msgs.msg"].String = SimpleNamespace
    monkeypatch.syspath_prepend(PACKAGE)
    for name in ("rharness_demo", "rharness_demo.node"):
        monkeypatch.delitem(sys.modules, name, raising=False)
    demo = importlib.import_module("rharness_demo.node")

    node = demo.DemoNode()
    try:
        await node.start()
        entities = json.loads(node.sent[demo.ENTITIES_TOPIC][0].data)
        assert "V1" in {entity["id"] for entity in entities}
        assert node.sent[demo.SITE_TOPIC]
        assert set(node._manifests) == {"scout_1", "scout_2", "drone_1", "operator_1"}
    finally:
        await node.stop()
        for name in ("rharness_demo", "rharness_demo.node"):
            sys.modules.pop(name, None)
