import threading
from concurrent.futures import ThreadPoolExecutor
from io import BytesIO

import pytest
from PIL import Image
from pydantic import ValidationError

from rharness.sensors import MAX_JPEG_BYTES, SensorSource, SensorStore


class Time:
    wall = 1_800_000_000.0
    elapsed = 100.0

    def advance(self, seconds):
        self.wall += seconds
        self.elapsed += seconds


@pytest.fixture
def sensors():
    time = Time()
    return time, SensorStore(
        [
            SensorSource(id="cctv", kind="camera", label="CCTV", max_age_s=1),
            SensorSource(id="gas", label="Gas", unit="% LEL", zone="bay_1", max_age_s=2),
        ],
        clock=lambda: time.wall,
        monotonic=lambda: time.elapsed,
    )


def image_bytes(format="JPEG", size=(64, 48), color="orange"):
    with BytesIO() as output:
        Image.new("RGB", size, color).save(output, format=format)
        return output.getvalue()


def test_camera_and_scalar_have_independent_lifetimes(sensors):
    time, store = sensors
    assert [(r.source.id, r.status) for r in store.readings()] == [
        ("cctv", "missing"),
        ("gas", "missing"),
    ]
    frame, capture = image_bytes(), time.wall - 0.25
    store.put_frame("cctv", frame, capture)
    store.put("gas", 12, capture)
    camera = store.read("cctv")
    assert (camera.status, camera.jpeg, camera.size, camera.age_s) == (
        "fresh",
        frame,
        (64, 48),
        0.25,
    )
    view = store.read("gas").view()
    assert view["value"] == 12.0 and view["unit"] == "% LEL" and view["captured_at"] == capture
    assert "jpeg" not in camera.view()

    time.advance(0.75)
    camera = store.read("cctv")
    assert camera.status == "stale" and camera.jpeg is None
    assert store.read("gas").status == "fresh"
    time.advance(1.0)
    gas = store.read("gas")
    # A stale value stays visible as history, but is marked and never counts as evidence.
    assert gas.status == "stale" and gas.value == 12.0


def test_clock_skew_and_wall_clock_corrections(sensors):
    time, store = sensors
    with pytest.raises(ValueError, match="future"):
        store.put("gas", 1, time.wall + 0.501)
    assert store.read("gas").status == "missing"
    store.put("gas", 1, time.wall + 0.5)
    assert store.read("gas").age_s == 0
    time.wall -= 3600
    time.elapsed += 2.0
    assert store.read("gas").status == "stale"


def test_reordered_and_duplicate_updates_leave_latest_unchanged(sensors):
    time, store = sensors
    store.put("gas", 1, time.wall - 5)
    assert store.read("gas").status == "stale"
    store.put("gas", 2, time.wall)
    for timestamp in (time.wall - 6, time.wall - 5, time.wall):
        with pytest.raises(ValueError, match="newer"):
            store.put("gas", 3, timestamp)
        assert store.read("gas").value == 2.0


@pytest.mark.parametrize("captured_at", [True, "1800000000", -1, float("nan"), float("inf")])
def test_invalid_capture_time_is_rejected(sensors, captured_at):
    _, store = sensors
    with pytest.raises(ValueError, match="Unix seconds"):
        store.put("gas", 1, captured_at)
    assert store.read("gas").status == "missing"


@pytest.mark.parametrize("value", [True, "1", None, float("nan"), float("inf")])
def test_invalid_values_are_rejected(sensors, value):
    _, store = sensors
    with pytest.raises(ValueError):
        store.put("gas", value)
    assert store.read("gas").status == "missing"


@pytest.mark.parametrize(
    "bad_frame",
    [
        b"",
        b"x" * (MAX_JPEG_BYTES + 1),
        b"junk\xff\xd9",
        image_bytes("PNG"),
        image_bytes()[:-2],
        image_bytes()[:64] + b"\xff\xd9",
        image_bytes(size=(4097, 8)),
        image_bytes(size=(2050, 2050)),
    ],
)
def test_bad_camera_payload_leaves_prior_sample_available(sensors, bad_frame):
    time, store = sensors
    store.put_frame("cctv", image_bytes(), time.wall - 0.1)
    good = store.read("cctv")
    with pytest.raises(ValueError, match="JPEG"):
        store.put_frame("cctv", bad_frame, time.wall)
    assert store.read("cctv") == good


def test_window_summarizes_a_trend_with_bounded_size(sensors):
    time, store = sensors
    assert store.window("gas", 60) == {"window_s": 60, "samples": 0}
    for step in range(100):
        store.put("gas", step)
        time.advance(1)
    trend = store.window("gas", 50, points=10)
    assert trend["samples"] == 50 and (trend["min"], trend["max"]) == (50, 99)
    assert len(trend["series"]) == 10
    means = [point["mean"] for point in trend["series"]]
    assert means == sorted(means)
    with pytest.raises(ValueError, match="window_s"):
        store.window("gas", 0)
    with pytest.raises(ValueError, match="not a scalar"):
        store.window("cctv", 10)


def test_sources_are_closed_and_owned(sensors):
    time, store = sensors
    for call in (
        lambda: store.read("ghost"),
        lambda: store.put("ghost", 1),
        lambda: store.put("cctv", 1),
        lambda: store.put_frame("gas", image_bytes()),
    ):
        with pytest.raises(ValueError):
            call()
    with pytest.raises(ValidationError):
        SensorSource(id="gas", label="Gas", provenance="truth")
    with pytest.raises(ValidationError):
        SensorSource(id="gas", label="Gas", max_age_s=float("inf"))
    extra = SensorSource(id="wind", label="Wind")
    store.configure([extra], owner="weather")
    with pytest.raises(ValueError, match="Duplicate"):
        store.configure([SensorSource(id="gas", label="Gas")], owner="weather")
    store.configure([], owner="weather")
    assert [r.source.id for r in store.readings()] == ["cctv", "gas"]


def test_concurrent_writes_preserve_latest_timestamp_and_matching_value(sensors):
    time, store = sensors
    barrier = threading.Barrier(2)

    def write(timestamp, value):
        barrier.wait(timeout=5)
        try:
            store.put("gas", value, timestamp)
        except ValueError as exc:
            assert "newer" in str(exc)

    with ThreadPoolExecutor(2) as executor:
        jobs = [executor.submit(write, time.wall - 0.1, 1), executor.submit(write, time.wall, 2)]
        for job in jobs:
            job.result(timeout=5)
    reading = store.read("gas")
    assert (reading.captured_at, reading.value) == (time.wall, 2.0)
