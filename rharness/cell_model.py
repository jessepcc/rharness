"""Build a MuJoCo model from workcell geometry. No mission data is stored here."""

from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path
from random import Random
from xml.etree import ElementTree as ET

import mujoco

ASSETS = Path(__file__).with_name("assets")


@dataclass(frozen=True)
class Station:
    id: str
    label: str
    xyz: tuple[float, float, float]


def _pad(world: ET.Element, station: Station, number: int) -> None:
    x, y, _ = station.xyz
    pad = ET.SubElement(world, "body", name=station.id, pos=f"{x} {y} 0")

    def tile(px, py, z, w, h, material, **options):
        return ET.SubElement(
            pad,
            "geom",
            type="box",
            pos=f"{px} {py} {z}",
            size=f"{w} {h} .001",
            material=material,
            **options,
        )

    tile(0, 0, 0.008, 0.141, 0.128, "ink")
    tile(0, 0, 0.011, 0.136, 0.123, "steel", name=f"{station.id}_rim")
    surface = tile(
        0,
        0,
        0.015,
        0.119,
        0.106,
        "white",
        name=f"{station.id}_surface",
        contype="1",
        conaffinity="1",
    )
    surface.set("size", ".119 .106 .003")
    for i, angle in enumerate((-0.78, 0.78)):
        tile(
            0,
            0,
            0.020,
            0.105,
            0.012,
            "ink",
            rgba="1 .25 .16 0",
            euler=f"0 0 {angle}",
            name=f"{station.id}_bar{i}",
        )
    # Small raised seven-segment station markers remain legible under the payload.
    dx = 0.182 if x > 0.4 else -0.182
    tile(dx, 0, 0.009, 0.041, 0.060, "ink")
    segments = [
        (0, 0.036),
        (0.022, 0.018),
        (0.022, -0.018),
        (0, -0.036),
        (-0.022, -0.018),
        (-0.022, 0.018),
        (0, 0),
    ]
    masks = [0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F]
    for idx, (u, v) in enumerate(segments):
        if masks[number] & (1 << idx):
            w, h = (0.020, 0.0045) if u == 0 else (0.0045, 0.016)
            tile(dx + u, v, 0.012, w, h, "white")


def _arm(tree: ET.Element, arm: dict, template: str) -> None:
    key = arm["id"]
    x, y = arm["base"]
    a, b = arm["links"]
    ET.SubElement(
        tree.find("asset"), "material", name=key, rgba=arm["color"], specular=".37", shininess=".5"
    )
    body = ET.fromstring(template.format(id=key, x=x, y=y, a=a, b=b, a2=a / 2, b2=b / 2))
    tree.find("worldbody").append(body)
    for dx in (-0.105, 0.105):
        for dy in (-0.11, 0.11):
            ET.SubElement(
                body,
                "geom",
                type="cylinder",
                pos=f"{dx} {dy} .06",
                size=".012 .004",
                material="ink",
            )
    for joint, kp, kv in (("shoulder", 1600, 98), ("elbow", 850, 38), ("lift", 1800, 50)):
        name = f"{key}_{joint}"
        ET.SubElement(
            tree.find("actuator"), "position", name=name, joint=name, kp=str(kp), kv=str(kv)
        )
    ET.SubElement(
        tree.find("equality"),
        "connect",
        name=key,
        site1=f"{key}_cup",
        site2="lid",
        active="false",
        solref=".007 1",
        solimp=".98 .999 .001",
    )


def build_model(seed: int):
    config = json.loads((ASSETS / "relay.json").read_text())
    tree = ET.parse(ASSETS / "relay.xml").getroot()
    world = tree.find("worldbody")
    template = (ASSETS / "scara.xml").read_text()
    rng = Random(seed)
    stations = {}
    for i, p in enumerate(config["stations"], start=1):
        station = Station(p["id"], p["label"], (rng.uniform(*p["x"]), rng.uniform(*p["y"]), 0.018))
        stations[station.id] = station
        _pad(world, station, i)
    for arm in config["arms"]:
        _arm(tree, arm, template)
    for sign in (-1, 1):
        for other in (-1, 1):
            ET.SubElement(
                world,
                "geom",
                type="box",
                pos=f"{sign * 1.31} {other * 0.52} -.40",
                size=".055 .055 .31",
                material="steel",
            )
        for i in range(-14, 15):
            ET.SubElement(
                world,
                "geom",
                type="box",
                pos=f"{i / 10} {sign * 0.579} .003",
                size=".002 .009 .001",
                material="ink",
            )
    model = mujoco.MjModel.from_xml_string(ET.tostring(tree, encoding="unicode"))
    return model, config["arms"], stations
