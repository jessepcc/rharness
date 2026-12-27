"""Sensors, interlocks and measured outcomes: what the harness decides without trusting a robot."""

import asyncio
import json

import pytest
from fakes import ARM, MANIFESTS, ROVER, Controlled, settled, single
from pydantic import ValidationError

from rharness.contracts import Check, Entity, Plan, Task
from rharness.fleet import Fleet
from rharness.sensors import SensorSource
from rharness.site import Document, Interlock, Site, Zone

SITE = Site(
    name="Test site",
    goal="Keep it safe",
    zones=[Zone(id="north", label="North", rect=[0, 0, 1, 1]), Zone(id="south", label="South")],
    sensors=[
        SensorSource(id="gas", label="Gas", unit="% LEL", zone="north", alarm_above=50),
        SensorSource(id="gas_test", label="Portable test", unit="% LEL", max_age_s=0.4),
        SensorSource(id="pressure", label="Pressure", unit="bar"),
        SensorSource(id="cctv", kind="camera", label="CCTV"),
    ],
    interlocks=[Interlock(zone="north", sensors=["gas", "gas_test"], below=10, exempt="ex")],
    documents=[Document(id="rules", title="Rules", text="No gas, no entry.")],
    entities=[Entity(id="V1", kind="valve", label="V1", attributes={"position": "open"})],
)


@pytest.fixture
async def fleet():
    f = Fleet(Controlled(), site=SITE, grace_s=0.1)
    await f.start()
    yield f
    await f.close()


def expecting(*checks, robot=ROVER, zone="south"):
    return single(robot, zone, expect=[Check(**check) for check in checks])


def wakes(fleet, kind):
    return [e["message"] for e in fleet.events if e["wake"] and e["kind"] == kind]


# Interlocks


async def test_no_evidence_means_no_entry_and_the_task_starts_when_evidence_arrives(fleet):
    plan = single(ARM)
    warning = fleet.validate(plan)["warnings"]
    assert len(warning) == 1 and "no fresh reading from gas, gas_test" in warning[0]
    run = fleet.dispatch(plan)
    assert run.jobs["test"].status == "queued"
    assert "Waiting for north entry" in run.jobs["test"].message
    assert len(wakes(fleet, "interlock")) == 1
    fleet.sensors.put("gas", 2.0)
    assert await fleet.backend.started() == (ARM, None)
    await fleet.backend.complete(ARM)
    assert run.status == "succeeded"


async def test_a_high_reading_keeps_the_zone_shut_after_it_expires_until_that_sensor_is_low(fleet):
    fleet.sensors.put("gas", 1.0)
    fleet.sensors.put("gas_test", 30.0)
    run = fleet.dispatch(single(ARM))
    await asyncio.sleep(0.12)
    assert run.jobs["test"].status == "queued"
    assert "gas_test reads 30 % LEL, limit 10" in fleet.denied(ARM)["north"]
    # The portable test expires. A clean fixed detector must not reopen the zone by itself.
    await asyncio.sleep(0.5)
    fleet.sensors.put("gas", 1.0)
    await asyncio.sleep(0.12)
    assert fleet.sensors.read("gas_test").status == "stale"
    assert run.jobs["test"].status == "queued"
    assert "gas_test last read 30 % LEL and has expired" in fleet.denied(ARM)["north"]
    # A retest that is lower, but not clearly below the limit, is not enough.
    fleet.sensors.put("gas_test", 9.0)
    await asyncio.sleep(0.12)
    assert run.jobs["test"].status == "queued"
    fleet.sensors.put("gas_test", 2.0)
    assert await fleet.backend.started() == (ARM, None)
    await fleet.backend.complete(ARM)


async def test_an_expired_low_reading_does_not_shut_a_zone_that_another_sensor_watches(fleet):
    fleet.sensors.put("gas_test", 2.0)
    await asyncio.sleep(0.5)
    fleet.sensors.put("gas", 1.0)
    await asyncio.sleep(0.12)
    assert fleet.sensors.read("gas_test").status == "stale"
    assert fleet.denied(ARM) == {}


async def test_a_tripped_interlock_reopens_only_clearly_below_its_limit(fleet):
    for value, denied in ((9.5, False), (10.0, True), (9.0, True), (7.9, False), (9.5, False)):
        fleet.sensors.put("gas", value)
        await asyncio.sleep(0.12)
        assert ("north" in fleet.denied(ARM)) is denied, value


async def test_the_exempt_rating_passes_and_other_zones_are_unaffected(fleet):
    fleet.sensors.put("gas", 90.0)
    fleet.register(MANIFESTS[ROVER].model_copy(update={"ratings": ["ex"]}))
    await asyncio.sleep(0.12)
    assert fleet.denied(ROVER) == {} and "north" in fleet.denied(ARM)
    fleet.dispatch(single(ROVER, "north"))
    assert await fleet.backend.started() == (ROVER, "north")
    await fleet.backend.complete(ROVER)


async def test_negative_and_zero_interlock_thresholds_keep_hysteresis_ordered(fleet):
    fleet.install(
        Site(
            name="Cold room",
            zones=[Zone(id="cold", label="Cold"), Zone(id="zero", label="Zero")],
            sensors=[
                SensorSource(id="temp_neg", label="Cold temp", unit="C"),
                SensorSource(id="temp_zero", label="Zero temp", unit="C"),
            ],
            interlocks=[
                Interlock(zone="cold", sensors=["temp_neg"], below=-10),
                Interlock(zone="zero", sensors=["temp_zero"], below=0),
            ],
        ),
        namespace="thermal",
    )
    for value, denied in ((-10.5, False), (-10.0, True), (-11.0, True), (-12.1, False)):
        fleet.sensors.put("temp_neg", value)
        await asyncio.sleep(0.12)
        assert ("cold" in fleet.denied(ARM)) is denied, value
    fleet.sensors.put("temp_zero", 0.0)
    await asyncio.sleep(0.12)
    reason = fleet.denied(ARM)["zero"]
    assert "temp_zero reads 0 C, limit 0" in reason and "reopens below" not in reason
    fleet.sensors.put("temp_zero", -0.1)
    await asyncio.sleep(0.12)
    assert "zero" not in fleet.denied(ARM)


async def test_interlock_denials_format_decimal_and_unitless_readings(fleet):
    fleet.install(
        Site(
            name="Pressure and index",
            zones=[Zone(id="pzone", label="Pressure"), Zone(id="uzone", label="Unitless")],
            sensors=[
                SensorSource(id="bar_s", label="Line pressure", unit="bar"),
                SensorSource(id="idx_s", label="Index"),
            ],
            interlocks=[
                Interlock(zone="pzone", sensors=["bar_s"], below=0.4),
                Interlock(zone="uzone", sensors=["idx_s"], below=1.5),
            ],
        ),
        namespace="extra",
    )
    fleet.sensors.put("bar_s", 0.45)
    fleet.sensors.put("idx_s", 1.75)
    await asyncio.sleep(0.12)
    assert "bar_s reads 0.45 bar, limit 0.4, reopens below 0.32" == fleet.denied(ARM)["pzone"]
    assert "idx_s reads 1.75, limit 1.5, reopens below 1.2" == fleet.denied(ARM)["uzone"]


async def test_multi_namespace_interlocks_enforce_exemptions_and_trips_independently(fleet):
    fleet.register(MANIFESTS[ROVER].model_copy(update={"ratings": ["ex"]}))
    site_b = Site(
        name="Thermal overlay",
        zones=[Zone(id="north", label="North")],
        sensors=[SensorSource(id="temp", label="Temp", unit="C")],
        interlocks=[Interlock(zone="north", sensors=["temp"], below=50)],
    )
    fleet.install(site_b, namespace="b")
    fleet.sensors.put("gas", 30.0)
    fleet.sensors.put("temp", 60.0)
    await asyncio.sleep(0.12)
    # Rated robot is exempt from gas, not from temp.
    assert "temp reads 60 C" in fleet.denied(ROVER)["north"]
    assert "gas reads" not in fleet.denied(ROVER)["north"]
    # Unrated robot sees both reasons.
    unrated = fleet.denied(ARM)["north"]
    assert "gas reads 30 % LEL" in unrated and "temp reads 60 C" in unrated and "; " in unrated
    # Clearing temp unblocks the rated robot while gas stays tripped for unrated robots.
    fleet.sensors.put("temp", 20.0)
    await asyncio.sleep(0.12)
    assert fleet.denied(ROVER) == {}
    assert "gas reads 30 % LEL" in fleet.denied(ARM)["north"]
    # Reinstalling namespace b must not clear namespace config's tripped gas interlock.
    fleet.install(site_b, namespace="b")
    fleet.sensors.put("gas", 9.0)
    fleet.sensors.put("temp", 20.0)
    await asyncio.sleep(0.12)
    assert "north" in fleet.denied(ARM)


# Alarms


async def test_alarms_wake_the_agent_once_per_crossing(fleet):
    for value in (10, 60, 70, 49, 60, 40):
        fleet.sensors.put("gas", float(value))
        await asyncio.sleep(0.12)
    assert wakes(fleet, "sensor") == ["gas alarm · 60 % LEL", "gas back to normal · 40 % LEL"]


# Measured outcomes


async def test_a_robots_own_success_report_is_not_enough(fleet):
    fleet.sensors.put("pressure", 4.0)
    run = fleet.dispatch(expecting({"sensor": "pressure", "op": "<", "value": 1, "within_s": 0.3}))
    await fleet.backend.started()
    await fleet.backend.complete(ROVER, data={"turned_deg": 90})
    job = run.jobs["test"]
    assert job.status == "verifying" and run.status == "running"
    await settled(fleet, run)
    assert job.status == "failed"
    assert "expected pressure < 1, measured 4.0" in job.message
    assert job.data == {"turned_deg": 90}


async def test_verification_frees_the_robot_and_gates_dependents(fleet):
    first = Task(
        id="first",
        robot=ROVER,
        skill="patrol",
        params={"zone": "south"},
        expect=[Check(sensor="pressure", op="<=", value=1, within_s=5)],
    )
    after = Task(
        id="after", robot=ROVER, skill="patrol", params={"zone": "south"}, depends_on=["first"]
    )
    run = fleet.dispatch(Plan(goal="chain", tasks=[first, after]))
    await fleet.backend.started()
    await fleet.backend.complete(ROVER)
    assert run.jobs["first"].status == "verifying" and run.jobs["after"].status == "queued"
    # Another run may use the robot and zone meanwhile.
    fleet.dispatch(single(ROVER, "south"))
    assert await fleet.backend.started() == (ROVER, "south")
    await fleet.backend.complete(ROVER)
    fleet.sensors.put("pressure", 0.5)
    assert await fleet.backend.started() == (ROVER, "south")
    assert run.jobs["first"].status == "succeeded"
    assert "verified pressure <= 1" in run.jobs["first"].message
    await fleet.backend.complete(ROVER)
    assert run.status == "succeeded"


async def test_a_condition_must_hold_and_stale_data_never_passes(fleet):
    check = {"sensor": "pressure", "op": ">", "value": 3, "within_s": 3, "hold_s": 0.3}
    run = fleet.dispatch(expecting(check))
    await fleet.backend.started()
    fleet.sensors.put("pressure", 4.0)
    await fleet.backend.complete(ROVER)
    await asyncio.sleep(0.15)
    fleet.sensors.put("pressure", 2.0)  # Dips before it has held long enough.
    await asyncio.sleep(0.15)
    assert run.jobs["test"].status == "verifying"
    fleet.sensors.put("pressure", 4.0)
    await settled(fleet, run)
    assert run.status == "succeeded"

    stale = fleet.dispatch(
        expecting({"sensor": "gas_test", "op": "<", "value": 9, "within_s": 0.2})
    )
    await fleet.backend.started()
    await fleet.backend.complete(ROVER)
    await settled(fleet, stale)
    assert "measured nothing fresh" in stale.jobs["test"].message


async def test_entity_checks_and_cancelling_a_verification(fleet):
    check = {"entity": "V1", "attribute": "position", "op": "==", "value": "closed"}
    run = fleet.dispatch(expecting(check))
    await fleet.backend.started()
    await fleet.backend.complete(ROVER)
    fleet.set_entities(
        [Entity(id="V1", kind="valve", label="V1", attributes={"position": "closed"})],
        namespace="site:config",
    )
    assert (await settled(fleet, run)).status == "succeeded"
    assert run.jobs["test"].checks == [
        {"check": "V1.position == closed", "measured": "closed", "passed": True}
    ]

    other = fleet.dispatch(expecting({**check, "value": "open"}))
    await fleet.backend.started()
    await fleet.backend.complete(ROVER)
    assert fleet.cancel(other.id).status == "cancelled"


async def test_plans_naming_unknown_evidence_are_rejected_before_motion(fleet):
    for check in (
        {"sensor": "nope", "op": "<", "value": 1},
        {"sensor": "cctv", "op": "<", "value": 1},
        {"entity": "V9", "attribute": "position", "op": "==", "value": "open"},
        {"entity": "V1", "attribute": "colour", "op": "==", "value": "red"},
    ):
        assert not fleet.validate(expecting(check))["valid"]
        with pytest.raises(ValueError):
            fleet.dispatch(expecting(check))
    assert fleet.backend.calls.empty()


@pytest.mark.parametrize(
    "check",
    [
        {"op": "<", "value": 1},
        {"sensor": "a", "entity": "b", "attribute": "c", "op": "<", "value": 1},
        {"entity": "b", "op": "==", "value": 1},
        {"sensor": "a", "op": "<", "value": "low"},
        {"sensor": "a", "op": "<", "value": True},
        {"sensor": "a", "op": "<", "value": 1, "within_s": 5, "hold_s": 5},
    ],
)
def test_malformed_checks_are_rejected(check):
    with pytest.raises(ValidationError):
        Check(**check)


# Site files and the agent's view


def test_site_round_trips_as_json_and_rejects_bad_references():
    assert Site.model_validate_json(SITE.model_dump_json()) == SITE
    data = SITE.model_dump()
    for key, value in (
        ("zones", data["zones"] * 2),
        ("sensors", data["sensors"] * 2),
        ("interlocks", [{"zone": "north", "sensors": ["cctv"], "below": 1}]),
        ("interlocks", [{"zone": "north", "sensors": ["ghost"], "below": 1}]),
    ):
        with pytest.raises(ValidationError):
            Site.model_validate({**data, key: value})


async def test_world_is_compact_and_json_safe(fleet):
    fleet.sensors.put("gas", 2.0)
    world = json.loads(json.dumps(fleet.world()))
    assert world["sensors"]["gas"] == 2.0
    assert world["sensors"]["pressure"] == "no reading"
    assert world["sensors"]["cctv"] == "camera, missing"
    update = json.loads(json.dumps(fleet.update(since=0)))
    assert not {"goal", "sensors"} & update.keys() and update["alarms"] == {}
    fleet.sensors.put("gas", 60.0)
    await asyncio.sleep(0.12)
    update = fleet.update(since=0)
    assert update["alarms"] == {"gas": 60.0} and "gas reads 60" in update["entry_denied"]["north"]
    site = json.loads(json.dumps(fleet.describe_site()))
    assert site["goal"] == "Keep it safe" and site["documents"][0]["id"] == "rules"
    assert site["interlocks"][0]["exempt"] == "ex"
