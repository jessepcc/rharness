"""Build the MuJoCo site: ring main, valves, bays, equipment and whichever robots are on shift."""

from __future__ import annotations

from importlib.resources import files
from math import atan2, cos, sin

import mujoco as mj
import numpy as np

from .plant import (
    CONSUMERS,
    PIPE_Z,
    PITCH,
    ROW_Y,
    SECTIONS,
    VALVES,
    Incident,
    section_x,
    section_y,
    valve_xy,
)

TIMESTEP = 0.005
LEVER_Z = PIPE_Z + 0.3
WEST, EAST = -PITCH / 2, 2.5 * PITCH
HEADER_X = WEST - PITCH + 1
BRIDGE_Z = 3.1
DOCK_X = -9.4
LANES = (-0.65, 0.65, 1.95, -1.95)
PAD = (DOCK_X, 5.0)

_SEGMENTS = {1: "bc", 2: "abged", 3: "abgcd", 4: "fgbc", 5: "afgcd", 6: "afgedc", 7: "abc"}
_STROKES = {
    "a": (0, 1, 1, 0),
    "b": (0.5, 0.5, 0, 1),
    "c": (0.5, -0.5, 0, 1),
    "d": (0, -1, 1, 0),
    "e": (-0.5, -0.5, 0, 1),
    "f": (-0.5, 0.5, 0, 1),
    "g": (0, 0, 1, 0),
}


def _v(*values: float) -> str:
    return " ".join(f"{v:.4g}" for v in values)


class _Xml:
    """Small helpers that keep the generated MJCF legible."""

    def __init__(self) -> None:
        self.parts: list[str] = []

    def geom(self, kind: str, material: str, solid: bool = False, **attributes) -> None:
        fields = " ".join(
            f'{key}="{_v(*value) if isinstance(value, (tuple, list)) else value}"'
            for key, value in attributes.items()
        )
        collide = ' contype="1" conaffinity="1"' if solid else ""
        self.parts.append(f'<geom type="{kind}" material="{material}"{collide} {fields}/>')

    def box(self, material, pos, size, **kw) -> None:
        self.geom("box", material, pos=pos, size=size, **kw)

    def pipe(self, material, start, end, radius, **kw) -> None:
        self.geom("cylinder", material, fromto=(*start, *end), size=f"{radius:.4g}", **kw)

    def digit(self, value: int, x: float, y: float, height: float, material: str) -> None:
        half = height / 2
        for key in _SEGMENTS[value]:
            cx, cy, across, along = _STROKES[key]
            self.box(
                material,
                (x + cx * half, y + cy * half, 0.012),
                (half * 0.5 * across + 0.035, half * 0.5 * along + 0.035, 0.003),
            )


def _equipment(xml: _Xml, section: int) -> None:
    """A recognisable consumer behind each bay."""
    x, side = section_x(section), 1 if section <= 3 else -1
    y = side * (ROW_Y + 2.6)
    kind = CONSUMERS[section - 1]
    xml.pipe("gas", (x + 1.6, side * ROW_Y, PIPE_Z), (x + 1.6, y, PIPE_Z), 0.05)
    if kind == "boiler":
        xml.geom("capsule", "steel", fromto=(x - 1.2, y, 1.2, x + 1, y, 1.2), size="0.85")
        xml.pipe("dark", (x - 1.1, y, 1.8), (x - 1.1, y, 4.2), 0.17)
        xml.box("dark", (x - 0.9, y, 0.25), (0.15, 0.8, 0.25))
        xml.box("dark", (x + 0.8, y, 0.25), (0.15, 0.8, 0.25))
    elif kind == "furnace":
        xml.box("brick", (x, y, 1.1), (1.3, 0.95, 1.1))
        xml.box("dark", (x, y - side * 0.96, 0.9), (0.5, 0.02, 0.45))
        xml.box("ember", (x, y - side * 0.985, 0.9), (0.36, 0.01, 0.3))
        xml.pipe("steel", (x + 0.8, y, 2.2), (x + 0.8, y, 4), 0.22)
    elif kind == "dryer":
        xml.pipe("steel", (x - 1.4, y, 1.35), (x + 1.3, y, 1.05), 0.75)
        for dx in (-0.8, 0.7):
            xml.pipe("dark", (x + dx - 0.08, y, 1.24), (x + dx + 0.08, y, 1.24), 0.83)
            xml.box("dark", (x + dx, y, 0.25), (0.2, 0.7, 0.25))
    elif kind == "kiln":
        xml.box("brick", (x, y, 0.9), (1.45, 0.9, 0.9))
        xml.geom("capsule", "brick", fromto=(x - 0.9, y, 1.7, x + 0.9, y, 1.7), size="0.6")
        xml.pipe("dark", (x - 0.8, y, 2), (x - 0.8, y, 3.6), 0.16)
    elif kind == "turbine":
        xml.box("dark", (x, y, 0.2), (1.5, 0.8, 0.2))
        xml.pipe("steel", (x - 1.2, y, 1), (x - 0.1, y, 1), 0.62)
        xml.pipe("tank", (x - 0.1, y, 1), (x + 1.2, y, 1), 0.42)
        xml.pipe("steel", (x - 1.35, y, 1), (x - 1.2, y, 1), 0.7)
    else:
        xml.box("wall", (x, y, 0.95), (1.5, 0.95, 0.95))
        xml.box("tank", (x, y, 1.95), (1.6, 1.05, 0.05))
        for dx in (-0.9, 0, 0.9):
            xml.box("glass", (x + dx, y - side * 0.955, 1.1), (0.32, 0.01, 0.34))


def _site_xml(incident: Incident) -> str:
    xml = _Xml()
    xml.geom("plane", "ground", True, size="40 40 .1", friction="1 .01 .001")
    xml.box("asphalt", ((DOCK_X + EAST) / 2, 0, 0.002), ((EAST - DOCK_X) / 2 + 1.4, 2.6, 0.002))
    for x in np.arange(DOCK_X + 1.6, EAST, 1.6):
        xml.box("paint", (x, 0, 0.006), (0.35, 0.03, 0.002))
    for side in (-1, 1):
        xml.box("hazard", ((WEST + EAST) / 2, side * 2.62, 0.006), (1.5 * PITCH, 0.05, 0.003))
        for edge in range(4):
            xml.box("hazard", (WEST + edge * PITCH, side * 4.4, 0.006), (0.04, 1.8, 0.003))
        xml.box("pad", ((WEST + EAST) / 2, side * 4.5, 0.002), (1.5 * PITCH, 1.85, 0.002))
        y = side * ROW_Y
        # The pipe run, its supports and the cable tray that hides it from directly above.
        xml.pipe("gas", (HEADER_X, y, PIPE_Z), (EAST + 0.9, y, PIPE_Z), 0.11, solid=True)
        for x in np.arange(HEADER_X + 1, EAST + 0.6, PITCH / 2):
            xml.box("dark", (x + 0.6, y, 0.4), (0.05, 0.12, 0.4))
            xml.pipe("steel", (x + 0.6, y + side * 0.32, 0), (x + 0.6, y + side * 0.32, 2.0), 0.05)
        xml.box("tray", ((HEADER_X + EAST) / 2 + 0.4, y, 2.02), ((EAST - HEADER_X) / 2, 0.3, 0.025))
        for edge in (-0.28, 0.28):
            xml.box(
                "steel",
                ((HEADER_X + EAST) / 2 + 0.4, y + edge, 2.07),
                ((EAST - HEADER_X) / 2, 0.02, 0.05),
            )
        # Risers and overhead bridges close the ring east and west without blocking the road.
        for x in (HEADER_X, EAST + 0.9):
            xml.geom("sphere", "gas", pos=(x, y, PIPE_Z), size="0.11")
            xml.pipe("gas", (x, y, PIPE_Z), (x, y, BRIDGE_Z), 0.11)
            xml.geom("sphere", "gas", pos=(x, y, BRIDGE_Z), size="0.11")
    for x in (HEADER_X, EAST + 0.9):
        xml.pipe("gas", (x, -ROW_Y, BRIDGE_Z), (x, ROW_Y, BRIDGE_Z), 0.11)
    # Supply: a spherical gas holder feeding the west header.
    xml.pipe("gas", (HEADER_X, 6.8, BRIDGE_Z), (HEADER_X, ROW_Y, BRIDGE_Z), 0.11)
    xml.geom("sphere", "tank", pos=(HEADER_X, 8.6, 2.6), size="1.9")
    xml.pipe("steel", (HEADER_X, 8.6, 2.5), (HEADER_X, 8.6, 2.7), 1.94)
    for angle in np.arange(0, 6.28, 1.0472):
        dx, dy = 1.7 * cos(angle), 1.7 * sin(angle)
        xml.pipe("dark", (HEADER_X + dx, 8.6 + dy, 0), (HEADER_X + dx, 8.6 + dy, 2.5), 0.07)
    for section in SECTIONS:
        x, y = section_x(section), section_y(section)
        side = 1 if y > 0 else -1
        for dx in (-1.5, 0, 1.5):
            xml.pipe("steel", (x + dx - 0.05, y, PIPE_Z), (x + dx + 0.05, y, PIPE_Z), 0.17)
        xml.digit(section, x, side * 3.05, 0.55, "ink")
        xml.box("detector", (x, y - side * 0.3, 1.5), (0.07, 0.05, 0.09))
        xml.pipe("steel", (x, y - side * 0.3, 1.6), (x, y - side * 0.3, 2.0), 0.012)
        _equipment(xml, section)
    # The permitted cold vent: a trailer behind the pipe, with its stack close to it.
    x, y, z = incident.vent_xyz
    side = 1 if y > 0 else -1
    back = y + side * 0.62
    xml.box("wall", (x - 0.4, back, 0.55), (0.75, 0.3, 0.2))
    for dx in (-0.85, 0.05):
        xml.pipe("dark", (x + dx, back - 0.32, 0.18), (x + dx, back + 0.32, 0.18), 0.18)
    xml.pipe("dark", (x, back, 0.65), (x, y, 0.65), 0.04)
    xml.pipe("hazard", (x, y, 0.62), (x, y, z), 0.045)
    # Docks and landing pad.
    for lane in LANES:
        xml.box("dock", (DOCK_X, lane, 0.007), (0.75, 0.52, 0.003))
    xml.geom("cylinder", "dock", pos=(*PAD, 0.02), size="0.75 0.02", solid=True)
    xml.geom("cylinder", "paint", pos=(*PAD, 0.024), size="0.5 0.018")
    xml.geom("cylinder", "dock", pos=(*PAD, 0.028), size="0.42 0.016")
    xml.pipe("steel", (WEST + 0.4, 2.9, 0), (WEST + 0.4, 2.9, 3.4), 0.035)

    valves = []
    for valve in VALVES:
        x, y = valve_xy(valve)
        side = 1 if y > 0 else -1
        span = "-1.5708 0" if side > 0 else "0 1.5708"
        for dx in (-0.16, 0.16):
            xml.pipe("steel", (x + dx - 0.03, y, PIPE_Z), (x + dx + 0.03, y, PIPE_Z), 0.18)
        xml.geom("sphere", "valve", pos=(x, y, PIPE_Z), size="0.15")
        xml.pipe("steel", (x, y, PIPE_Z), (x, y, LEVER_Z - 0.02), 0.03)
        xml.digit(valve, x, side * 6.0, 0.55, "valve")
        valves.append(
            f'<body name="V{valve}" pos="{_v(x, y, LEVER_Z)}">'
            f'<joint name="V{valve}" axis="0 0 1" range="{span}" limited="true" damping=".6" '
            'frictionloss="1.2" armature=".01"/>'
            '<geom type="cylinder" size=".045 .025" material="dark" mass=".3"/>'
            '<geom type="box" pos=".2 0 0" size=".2 .016 .012" material="lever" mass=".4" '
            'contype="1" conaffinity="1" friction=".3 .005 .0001"/>'
            '<geom type="capsule" fromto=".34 0 0 .43 0 0" size=".022" material="grip" mass=".1"/>'
            "</body>"
        )
    return f"""
<mujoco model="ring_main">
  <compiler angle="radian"/>
  <option timestep="{TIMESTEP}" integrator="implicitfast" density="1.2" viscosity="1.8e-5"/>
  <visual>
    <global offwidth="1280" offheight="720" fovy="45"/>
    <headlight ambient=".34 .36 .38" diffuse=".2 .2 .2" specular=".1 .1 .1"/>
    <quality shadowsize="4096" offsamples="4"/>
    <map znear=".01" zfar="60" shadowclip="1.2" haze=".25"/>
    <rgba haze=".84 .89 .93 1"/>
  </visual>
  <default><geom contype="0" conaffinity="0" group="0"/></default>
  <asset>
    <texture type="skybox" builtin="gradient" rgb1=".78 .86 .93" rgb2=".93 .96 .98" width="256" height="512"/>
    <texture name="speckle" type="2d" builtin="flat" mark="random" random=".12" rgb1=".62 .65 .66" markrgb=".58 .61 .62" width="512" height="512"/>
    <texture name="tar" type="2d" builtin="flat" mark="random" random=".2" rgb1=".34 .36 .39" markrgb=".31 .33 .36" width="512" height="512"/>
    <material name="ground" texture="speckle" texrepeat="1 1" texuniform="true" reflectance="0" specular="0"/>
    <material name="asphalt" texture="tar" texrepeat="1 1" texuniform="true" specular="0"/>
    <material name="pad" rgba=".74 .77 .78 1" specular="0"/>
    <material name="paint" rgba=".95 .96 .97 1" specular="0"/>
    <material name="ink" rgba=".25 .3 .35 1" specular="0"/>
    <material name="hazard" rgba=".95 .72 .1 1" specular="0"/>
    <material name="dock" rgba=".05 .5 .47 1" specular=".1"/>
    <material name="gas" rgba=".97 .77 .13 1" specular=".5" shininess=".5"/>
    <material name="steel" rgba=".68 .71 .75 1" specular=".6" shininess=".6"/>
    <material name="tank" rgba=".93 .95 .96 1" specular=".6" shininess=".7"/>
    <material name="dark" rgba=".2 .22 .26 1" specular=".3"/>
    <material name="tray" rgba=".45 .49 .54 1" specular=".2"/>
    <material name="valve" rgba=".17 .35 .62 1" specular=".5" shininess=".5"/>
    <material name="lever" rgba=".86 .16 .14 1" specular=".5" shininess=".5"/>
    <material name="grip" rgba=".3 .04 .04 1"/>
    <material name="brick" rgba=".66 .4 .31 1" specular=".05"/>
    <material name="ember" rgba="1 .5 .12 1" emission=".8"/>
    <material name="wall" rgba=".88 .9 .91 1" specular=".1"/>
    <material name="glass" rgba=".3 .45 .56 1" specular=".9" shininess=".9"/>
    <material name="detector" rgba=".1 .62 .56 1" emission=".3"/>
    <material name="sock" rgba=".98 .42 .1 1" specular="0"/>
  </asset>
  <worldbody>
    <light directional="true" pos="-6 -10 22" dir=".3 .42 -1" diffuse=".58 .56 .52" specular=".2 .2 .2" castshadow="true"/>
    <light directional="true" pos="8 8 16" dir="-.3 -.2 -1" diffuse=".12 .13 .15" castshadow="false"/>
    <camera name="overview" pos="1.9 -16.2 20.2" xyaxes="1 0 0 0 .775 .632" fovy="41"/>
    {"".join(xml.parts)}
    {"".join(valves)}
    <body name="windsock" mocap="true" pos="{_v(WEST + 0.4, 2.9, 3.35)}">
      <geom type="capsule" fromto="0 0 0 .3 0 -.02" size=".13" material="sock"/>
      <geom type="capsule" fromto=".3 0 -.02 .6 0 -.06" size=".1" material="paint"/>
      <geom type="capsule" fromto=".6 0 -.06 .9 0 -.12" size=".075" material="sock"/>
    </body>
  </worldbody>
</mujoco>"""


def build(incident: Incident, roster: dict[str, str]) -> mj.MjModel:
    """Compile the site with one body per roster entry, named ``<robot>/...``."""
    spec = mj.MjSpec.from_string(_site_xml(incident))
    lanes = iter(LANES)
    pads = 0
    for robot, kind in roster.items():
        xml = files("rharness.sim").joinpath(f"assets/{kind}.xml").read_text()
        child = mj.MjSpec.from_string(xml)
        if kind == "drone":
            place = (PAD[0], PAD[1] + 1.7 * pads, 0.04)
            pads += 1
        else:
            place = (DOCK_X, next(lanes), 0.005)
        frame = spec.worldbody.add_frame(pos=place)
        spec.attach(child, frame=frame, prefix=f"{robot}/")
    return spec.compile()


def windsock_quat(wind: np.ndarray) -> np.ndarray:
    half = atan2(wind[1], wind[0]) / 2
    return np.array([cos(half), 0, 0, sin(half)])
