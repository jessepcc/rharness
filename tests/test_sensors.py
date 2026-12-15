import threading
from concurrent.futures import ThreadPoolExecutor
from io import BytesIO

import pytest
from PIL import Image
from pydantic import ValidationError

from rharness.sensors import (
    MAX_JPEG_BYTES,
    MAX_SENSOR_SOURCES,
    SensorSource,
    SensorStore,
    WifiOccupancy,
)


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
            SensorSource(id="phone", kind="camera", provenance="recorded", max_age_s=1),
            SensorSource(id="wifi", kind="wifi_occupancy", provenance="live", zone="desk"),
        ],
        clock=lambda: time.wall,
        monotonic=lambda: time.elapsed,
    )


def image_bytes(format="JPEG", size=(64, 48), color="orange"):
    with BytesIO() as output:
        Image.new("RGB", size, color).save(output, format=format)
        return output.getvalue()


def test_camera_and_occupancy_have_independent_lifetimes(sensors):
    time, store = sensors
    assert [(row.id, row.status) for row in store.observations()] == [
        ("phone", "missing"),
        ("wifi", "missing"),
    ]
    assert store.observe("phone").jpeg is None
    frame = image_bytes()
    capture = time.wall - 0.25
    camera = store.put_camera("phone", capture, frame)
    wifi = store.put_wifi("wifi", capture, WifiOccupancy(occupied=False, confidence=0.8))
    assert camera.metadata.status == "fresh"
    assert camera.metadata.provenance == "recorded"
    assert camera.metadata.captured_at == capture
    assert camera.metadata.received_at == time.wall
    assert camera.metadata.age_s == 0.25
    assert (camera.metadata.width, camera.metadata.height) == (64, 48)
    assert camera.jpeg == frame
    assert wifi.metadata.status == "fresh"
    assert wifi.metadata.provenance == "live"
    assert wifi.metadata.zone == "desk"
    assert wifi.metadata.occupancy == WifiOccupancy(occupied=False, confidence=0.8)
    assert wifi.jpeg is None
    metadata = [row.model_dump(mode="json") for row in store.observations()]
    assert "jpeg" not in metadata[0]
    assert "robot" not in metadata[0]

    time.advance(0.75)
    camera = store.observe("phone")
    assert camera.metadata.status == "stale"
    assert camera.metadata.age_s == 1.0
    assert camera.metadata.captured_at == capture
    assert camera.metadata.width is None
    assert camera.jpeg is None
    assert store.observe("wifi").metadata.status == "fresh"

    time.advance(1.0)
    wifi = store.observe("wifi")
    assert wifi.metadata.status == "stale"
    assert wifi.metadata.occupancy is None


def test_clock_skew_and_wall_clock_corrections(sensors):
    time, store = sensors
    reading = WifiOccupancy(occupied=True)
    with pytest.raises(ValueError, match="future"):
        store.put_wifi("wifi", time.wall + 0.501, reading)
    assert store.observe("wifi").metadata.status == "missing"
    accepted = store.put_wifi("wifi", time.wall + 0.5, reading)
    assert accepted.metadata.age_s == 0
    time.wall -= 3600
    time.elapsed += 2.0
    assert store.observe("wifi").metadata.status == "stale"


def test_reordered_and_duplicate_updates_leave_latest_unchanged(sensors):
    time, store = sensors
    capture = time.wall - 5
    assert store.put_camera("phone", capture, image_bytes()).metadata.status == "stale"
    frame = image_bytes(color="green")
    latest = store.put_camera("phone", time.wall, frame)

    for timestamp in (capture - 1, capture, time.wall):
        with pytest.raises(ValueError, match="newer"):
            store.put_camera("phone", timestamp, image_bytes())
        assert store.observe("phone") == latest

    time.advance(0.5)
    replacement = store.put_camera("phone", time.wall, image_bytes(color="blue"))
    assert store.observe("phone") == replacement
    assert replacement.jpeg != latest.jpeg


@pytest.mark.parametrize("captured_at", [True, "1800000000", -1, float("nan"), float("inf")])
def test_invalid_capture_time_is_rejected(sensors, captured_at):
    _, store = sensors
    with pytest.raises(ValueError, match="finite, nonnegative Unix seconds"):
        store.put_wifi("wifi", captured_at, WifiOccupancy(occupied=True))
    assert store.observe("wifi").metadata.status == "missing"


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
    good = store.put_camera("phone", time.wall - 0.1, image_bytes())
    with pytest.raises(ValueError, match="JPEG"):
        store.put_camera("phone", time.wall, bad_frame)
    assert store.observe("phone") == good


def test_configured_kind_provenance_and_closed_schema(sensors):
    time, store = sensors
    with pytest.raises(ValueError, match="Unknown"):
        store.observe("unconfigured")
    with pytest.raises(ValueError, match="Unknown"):
        store.put_camera("unconfigured", time.wall, image_bytes())
    with pytest.raises(ValueError, match="Payload kind"):
        store.put_wifi("phone", time.wall, WifiOccupancy(occupied=True))
    with pytest.raises(ValueError, match="Payload kind"):
        store.put_camera("wifi", time.wall, image_bytes())
    with pytest.raises(ValueError, match="occupancy estimate"):
        store.put_wifi("wifi", time.wall, {"occupied": True})
    with pytest.raises(ValidationError):
        SensorSource(id="wifi", kind="wifi_occupancy", provenance="live")
    with pytest.raises(ValidationError):
        SensorSource(id="wifi", kind="wifi_occupancy", provenance="truth", zone="desk")
    with pytest.raises(ValidationError):
        WifiOccupancy(occupied=True, world_state={"actual_occupants": 2})
    with pytest.raises(ValidationError):
        WifiOccupancy(occupied=True, confidence=1.1)
    with pytest.raises(ValidationError):
        WifiOccupancy(occupied="false")
    with pytest.raises(ValidationError):
        SensorSource(id="phone", kind="camera", provenance="live", max_age_s=float("inf"))


def test_store_rejects_duplicate_and_excess_sources():
    source = SensorSource(id="phone", kind="camera", provenance="simulated")
    with pytest.raises(ValueError, match="Duplicate"):
        SensorStore([source, source])
    with pytest.raises(ValueError, match="At most"):
        SensorStore(
            SensorSource(id=f"phone{i}", kind="camera", provenance="simulated")
            for i in range(MAX_SENSOR_SOURCES + 1)
        )


def test_concurrent_writes_preserve_latest_timestamp_and_matching_jpeg(sensors):
    time, store = sensors
    barrier = threading.Barrier(2)
    latest_jpeg = image_bytes(color="green")

    def write(timestamp, frame):
        barrier.wait(timeout=5)
        try:
            return store.put_camera("phone", timestamp, frame)
        except ValueError as exc:
            assert "newer" in str(exc)
            return None

    with ThreadPoolExecutor(2) as executor:
        older = executor.submit(write, time.wall - 0.1, image_bytes(color="red"))
        newer = executor.submit(write, time.wall, latest_jpeg)
        older.result(timeout=5)
        accepted = newer.result(timeout=5)
    assert accepted == store.observe("phone")
    assert accepted.metadata.captured_at == time.wall
    assert accepted.jpeg == latest_jpeg
