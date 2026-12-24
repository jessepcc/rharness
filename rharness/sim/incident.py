"""Turn a seeded incident into the site an agent sees: instruments, rules and paperwork.

Nothing here states where the leak is. Two details are easy to miss without the paperwork: the
ring's open point may have moved since the drawing, and one visible plume is permitted.
"""

from __future__ import annotations

from ..contracts import Entity, Manifest, Skill
from ..sensors import SensorSource
from ..site import REOPEN, Document, Interlock, Site, Zone
from .plant import (
    CONSUMERS,
    ENTRY_LEL,
    MIN_BAR,
    PITCH,
    ROW_Y,
    SECTIONS,
    VALVES,
    Incident,
    section_x,
    section_y,
    valve_xy,
)
from .robots import ROAD_Y, valve_access

GAS_TEST_S = 120.0
NORMAL_OPEN_POINT = 4
GROUND = [f"bay_{s}" for s in SECTIONS] + ["yard_north", "yard_south"]

GOAL = (
    "Gas is leaking somewhere on the ring main. Find the leaking section, cut it off from the "
    f"supply, and finish with every other consumer in service above {MIN_BAR:g} bar. Limit the "
    "gas released and never expose a robot without the 'ex' rating to gas."
)


def _zones() -> list[Zone]:
    half, reach = PITCH / 2, ROW_Y + 1.0
    zones = []
    for s in SECTIONS:
        x, north = section_x(s), section_y(s) > 0
        ys = (ROAD_Y, reach) if north else (-reach, -ROAD_Y)
        zones.append(Zone(id=f"bay_{s}", label=f"Bay {s}", rect=[x - half, ys[0], x + half, ys[1]]))
    zones.append(Zone(id="yard_north", label="North yard", rect=[-6.5, ROAD_Y, -half, reach]))
    zones.append(Zone(id="yard_south", label="South yard", rect=[-6.5, -reach, -half, -ROAD_Y]))
    zones += [Zone(id=f"air_{s}", label=f"Airspace above bay {s}") for s in SECTIONS]
    return zones


def _sensors(speed: float) -> list[SensorSource]:
    def scalar(id: str, label: str, unit: str, zone: str | None = None, **extra) -> SensorSource:
        return SensorSource(
            id=id, label=label, unit=unit, zone=zone, provenance="simulated", **extra
        )

    sources = [
        scalar("flow_north", "Supply flow into the ring through V1", "m3/h"),
        scalar("flow_south", "Supply flow into the ring through V7", "m3/h"),
        scalar("wind_toward", "Direction the wind blows toward, 0 = +x, 90 = +y", "deg"),
        scalar("wind_speed", "Wind speed", "m/s"),
    ]
    for s in SECTIONS:
        name = CONSUMERS[s - 1]
        sources += [
            scalar(f"flow_{s}", f"Metered flow taken by the {name} on L{s}", "m3/h", f"bay_{s}"),
            scalar(
                f"pressure_{s}", f"Pressure in L{s}", "bar", f"bay_{s}", alarm_below=float(MIN_BAR)
            ),
        ]
    for zone in GROUND:
        key = zone.removeprefix("bay_")
        where = "over the pipe" if zone.startswith("bay") else "near the header"
        sources += [
            scalar(f"gas_{key}", f"Fixed gas detector {where} in {zone}", "% LEL", zone),
            scalar(
                f"gas_test_{key}",
                f"Highest gas in the last scout inspection of {zone}",
                "% LEL",
                zone,
                max_age_s=max(5.0, GAS_TEST_S / speed),
            ),
        ]
    sources.append(
        SensorSource(
            id="cctv",
            kind="camera",
            label="Fixed color camera over the whole site. Gas is invisible to it",
            provenance="simulated",
            max_age_s=5.0,
        )
    )
    return sources


def _documents(incident: Incident) -> list[Document]:
    valves = "; ".join(
        f"V{v} at ({valve_xy(v)[0]:g}, {valve_xy(v)[1]:g}) from {' or '.join(valve_access(v))}"
        for v in VALVES
    )
    consumers = ", ".join(f"L{s} {CONSUMERS[s - 1]}" for s in SECTIONS)
    if incident.open_point == NORMAL_OPEN_POINT:
        ring = f"05:50 Ring open point checked: V{NORMAL_OPEN_POINT} closed, all others open."
    else:
        ring = (
            f"05:50 V{incident.open_point} closed for seat inspection and V{NORMAL_OPEN_POINT} "
            f"opened to keep supply. The ring open point is now V{incident.open_point}."
        )
    return [
        Document(
            id="drawing",
            title="Ring main drawing GR-01, revision C",
            text=(
                "One supply header feeds a loop of six pipe sections split by seven hand valves. "
                "Order around the loop: header, V1, L1, V2, L2, V3, L3, V4, L4, V5, L5, V6, L6, V7, "
                f"header. Section Ln runs through bay_n. Each feeds one consumer: {consumers}. "
                f"Normal state: V{NORMAL_OPEN_POINT} closed as the open point, every other valve "
                "open, so the ring runs as two legs. Coordinates are metres, +x east, +y north. "
                f"Valve levers and where to stand: {valves}. Levers have no remote position signal."
            ),
        ),
        Document(
            id="permits",
            title="Permits to work, today",
            text=(
                f"PTW-118, 07:00 to 19:00, bay_{incident.vent_section}: cold venting of trailer "
                "T-14 through a 1.1 m stack behind the pipe. A methane plume is expected all shift. The "
                "trailer is not connected to the ring main and must not be disturbed."
            ),
        ),
        Document(
            id="shift_log",
            title="Shift log, today",
            text=(
                f"{ring} 07:40 Fixed detector gas_{incident.offline_detector} failed its self-test "
                "and is offline until replaced. 09:05 Smell of gas reported from the road. "
                "Production has not changed."
            ),
        ),
        Document(
            id="rules",
            title="Site rules",
            text=(
                f"A robot without the 'ex' rating may enter a bay or yard only while a gas reading "
                f"there is fresh and below {ENTRY_LEL:g}% LEL. A scout inspection counts as a gas "
                f"test for {GAS_TEST_S:g} s. A high reading does not expire: if a scout finds "
                f"{ENTRY_LEL:g}% LEL or more, the area stays shut until a new inspection reads "
                f"below {ENTRY_LEL * REOPEN:g}% LEL. Consumers on the leaking section may go out of "
                "service. Restore every other consumer. Return valves to a state that keeps the "
                "leaking section shut off on both sides."
            ),
        ),
    ]


def site(incident: Incident, speed: float) -> Site:
    return Site(
        name="Ring main gas leak",
        goal=GOAL,
        zones=_zones(),
        sensors=_sensors(speed),
        interlocks=[
            Interlock(
                zone=zone,
                sensors=[
                    f"gas_{zone.removeprefix('bay_')}",
                    f"gas_test_{zone.removeprefix('bay_')}",
                ],
                below=ENTRY_LEL,
                exempt="ex",
            )
            for zone in GROUND
        ],
        documents=_documents(incident),
    )


def entities(seen: dict[int, tuple[str, str]]) -> list[Entity]:
    """Valves and consumers. A valve position is unknown until a robot reads the lever."""
    items = []
    for v in VALVES:
        position, robot = seen.get(v, ("unknown", ""))
        attributes: dict = {"position": position, "reach_from": list(valve_access(v))}
        if robot:
            attributes["read_by"] = robot
        x, y = valve_xy(v)
        items.append(
            Entity(id=f"V{v}", kind="valve", label=f"V{v}", pose=[x, y], attributes=attributes)
        )
    for s in SECTIONS:
        items.append(
            Entity(
                id=CONSUMERS[s - 1],
                kind="consumer",
                label=f"{CONSUMERS[s - 1].capitalize()} on L{s}",
                zone=f"bay_{s}",
                pose=[section_x(s), section_y(s)],
                attributes={"section": f"L{s}", "needs_bar": float(MIN_BAR)},
            )
        )
    return items


def _choice(options: list[str]) -> dict:
    return {"type": "string", "enum": options}


def _schema(**properties) -> dict:
    return {
        "type": "object",
        "properties": properties,
        "required": list(properties),
        "additionalProperties": False,
    }


_RETURN = Skill(
    name="return_home",
    description="Go back to the dock or landing pad and wait there.",
    params_schema=_schema(),
    nominal_duration_s=15.0,
)


def manifest(robot: str, kind: str) -> Manifest:
    if kind == "scout":
        return Manifest(
            id=robot,
            hardware="Tracked rover (MuJoCo)",
            policy="Lane driving and pipe following",
            ratings=["ex"],
            cameras=["mast"],
            skills=[
                Skill(
                    name="inspect_bay",
                    description=(
                        "Drive along a bay's pipework with a gas sniffer 0.45 m from the pipe, then "
                        "leave the bay clear. Returns a gas profile along x, the lever position of "
                        "each valve in reach and a photo. Also records the bay's gas test."
                    ),
                    params_schema=_schema(bay=_choice([f"bay_{s}" for s in SECTIONS])),
                    zone_param="bay",
                    nominal_duration_s=28.0,
                ),
                _RETURN,
            ],
        )
    if kind == "operator":
        return Manifest(
            id=robot,
            hardware="Tracked mobile manipulator (MuJoCo)",
            policy="Lane driving and contact-rich lever turning",
            cameras=["workspace"],
            skills=[
                Skill(
                    name="operate_valve",
                    description=(
                        "Stand in the given bay, turn one valve lever a quarter turn and leave the "
                        "bay clear. Succeeds only if the lever is then measured in position. The "
                        "onboard gas monitor withdraws the robot at 20% LEL."
                    ),
                    params_schema=_schema(
                        valve=_choice([f"V{v}" for v in VALVES]),
                        position=_choice(["open", "closed"]),
                        bay=_choice(GROUND),
                    ),
                    zone_param="bay",
                    nominal_duration_s=30.0,
                ),
                _RETURN,
            ],
        )
    return Manifest(
        id=robot,
        hardware="Quadrotor (MuJoCo)",
        policy="Cascaded thrust control",
        cameras=["down", "gas"],
        skills=[
            Skill(
                name="survey",
                description=(
                    "Hover above a bay and take an optical gas image looking straight down. Gas "
                    "shows in orange. The cable tray hides the pipe itself, so a plume first "
                    "appears a little downwind of its source."
                ),
                params_schema=_schema(area=_choice([f"air_{s}" for s in SECTIONS])),
                zone_param="area",
                nominal_duration_s=12.0,
            ),
            _RETURN,
        ],
    )
