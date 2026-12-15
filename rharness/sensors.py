"""Latest observations from configured, independent sensor sources."""

from __future__ import annotations

import time
from collections.abc import Callable, Iterable
from dataclasses import dataclass
from io import BytesIO
from threading import Lock
from typing import Annotated, Literal

from PIL import Image
from pydantic import ConfigDict, Field, TypeAdapter, ValidationError, model_validator

from .contracts import Contract, Name

MAX_JPEG_BYTES = 1024 * 1024
MAX_JPEG_PIXELS = 4 * 1024 * 1024
MAX_JPEG_SIDE = 4096
MAX_SENSOR_SOURCES = 32
MAX_FUTURE_S = 0.5

SensorKind = Literal["camera", "wifi_occupancy"]
SensorProvenance = Literal["simulated", "recorded", "live"]
SensorStatus = Literal["fresh", "stale", "missing"]
_CAPTURE_TIME = TypeAdapter(Annotated[float, Field(ge=0, allow_inf_nan=False, strict=True)])


class SensorSource(Contract):
    model_config = ConfigDict(frozen=True)

    id: Name
    kind: SensorKind
    provenance: SensorProvenance
    max_age_s: float = Field(default=2.0, gt=0)
    zone: Name | None = None

    @model_validator(mode="after")
    def check_zone(self) -> SensorSource:
        if self.kind == "wifi_occupancy" and self.zone is None:
            raise ValueError("Wi-Fi occupancy requires a configured zone")
        return self


class WifiOccupancy(Contract):
    """An upstream estimate for the source's configured zone."""

    model_config = ConfigDict(frozen=True)

    occupied: bool
    confidence: float | None = Field(default=None, ge=0, le=1)


class SensorMetadata(SensorSource):
    status: SensorStatus
    captured_at: float | None = None
    received_at: float | None = None
    age_s: float | None = None
    occupancy: WifiOccupancy | None = None
    width: int | None = None
    height: int | None = None


@dataclass(frozen=True, slots=True)
class SensorObservation:
    metadata: SensorMetadata
    jpeg: bytes | None = None


@dataclass(frozen=True, slots=True)
class _CameraFrame:
    jpeg: bytes
    width: int
    height: int


@dataclass(frozen=True, slots=True)
class _Sample:
    payload: _CameraFrame | WifiOccupancy
    captured_at: float
    received_at: float
    received_monotonic: float


def _jpeg_frame(jpeg: bytes) -> _CameraFrame:
    if not isinstance(jpeg, bytes) or not (0 < len(jpeg) <= MAX_JPEG_BYTES):
        raise ValueError("JPEG must be between 1 byte and 1 MiB")
    if not jpeg.endswith(b"\xff\xd9"):
        raise ValueError("Incomplete JPEG frame")
    try:
        with Image.open(BytesIO(jpeg), formats=("JPEG",)) as image:
            width, height = image.size
            if width > MAX_JPEG_SIDE or height > MAX_JPEG_SIDE or width * height > MAX_JPEG_PIXELS:
                raise ValueError("JPEG dimensions exceed the sensor limits")
            image.load()
    except (OSError, SyntaxError, Image.DecompressionBombError):
        raise ValueError("Invalid JPEG frame") from None
    return _CameraFrame(jpeg, width, height)


class SensorStore:
    """Hold at most one validated sample per source, with atomic updates and reads."""

    def __init__(
        self,
        sources: Iterable[SensorSource],
        *,
        clock: Callable[[], float] = time.time,
        monotonic: Callable[[], float] = time.monotonic,
    ) -> None:
        self._sources: dict[str, SensorSource] = {}
        for source in sources:
            if source.id in self._sources:
                raise ValueError("Duplicate sensor source ID")
            if len(self._sources) >= MAX_SENSOR_SOURCES:
                raise ValueError(f"At most {MAX_SENSOR_SOURCES} sensor sources may be configured")
            self._sources[source.id] = source
        self._clock = clock
        self._monotonic = monotonic
        self._latest: dict[str, _Sample] = {}
        self._lock = Lock()

    def put_camera(self, source_id: str, captured_at: float, jpeg: bytes) -> SensorObservation:
        source = self._source(source_id, "camera")
        captured_at = self._capture_time(captured_at)
        return self._put(source, captured_at, _jpeg_frame(jpeg))

    def put_wifi(
        self, source_id: str, captured_at: float, reading: WifiOccupancy
    ) -> SensorObservation:
        source = self._source(source_id, "wifi_occupancy")
        captured_at = self._capture_time(captured_at)
        if not isinstance(reading, WifiOccupancy):
            raise ValueError("Expected a Wi-Fi occupancy estimate")
        return self._put(source, captured_at, reading)

    def observe(self, source_id: str) -> SensorObservation:
        source = self._source(source_id)
        with self._lock:
            return self._observe(source, self._monotonic())

    def observations(self) -> list[SensorMetadata]:
        """List agent-visible observations at one local clock tick, without image bytes."""
        with self._lock:
            now = self._monotonic()
            return [self._observe(source, now).metadata for source in self._sources.values()]

    def _source(self, source_id: str, kind: SensorKind | None = None) -> SensorSource:
        source = self._sources.get(source_id)
        if source is None:
            raise ValueError("Unknown sensor source")
        if kind is not None and source.kind != kind:
            raise ValueError("Payload kind does not match the sensor source")
        return source

    @staticmethod
    def _capture_time(captured_at: float) -> float:
        try:
            return _CAPTURE_TIME.validate_python(captured_at)
        except ValidationError as exc:
            raise ValueError("Capture time must be finite, nonnegative Unix seconds") from exc

    def _put(
        self,
        source: SensorSource,
        captured_at: float,
        payload: _CameraFrame | WifiOccupancy,
    ) -> SensorObservation:
        with self._lock:
            received_at = self._clock()
            received_monotonic = self._monotonic()
            if captured_at > received_at + MAX_FUTURE_S:
                raise ValueError("Capture time is too far in the future")
            previous = self._latest.get(source.id)
            if previous is not None and captured_at <= previous.captured_at:
                raise ValueError("Capture time must be newer than the last accepted sample")
            self._latest[source.id] = _Sample(payload, captured_at, received_at, received_monotonic)
            return self._observe(source, received_monotonic)

    def _observe(self, source: SensorSource, now: float) -> SensorObservation:
        metadata = source.model_dump()
        sample = self._latest.get(source.id)
        if sample is None:
            return SensorObservation(SensorMetadata(**metadata, status="missing"))

        age_s = max(0.0, sample.received_at - sample.captured_at) + (
            now - sample.received_monotonic
        )
        metadata.update(captured_at=sample.captured_at, received_at=sample.received_at, age_s=age_s)
        if age_s >= source.max_age_s:
            return SensorObservation(SensorMetadata(**metadata, status="stale"))
        if isinstance(sample.payload, WifiOccupancy):
            return SensorObservation(
                SensorMetadata(**metadata, status="fresh", occupancy=sample.payload)
            )
        frame = sample.payload
        return SensorObservation(
            SensorMetadata(**metadata, status="fresh", width=frame.width, height=frame.height),
            frame.jpeg,
        )
