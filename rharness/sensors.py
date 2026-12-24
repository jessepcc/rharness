"""Fixed site sensors: validated, time-stamped and independent of any robot."""

from __future__ import annotations

import math
import time
from collections import deque
from collections.abc import Callable, Iterable
from dataclasses import dataclass, field
from io import BytesIO
from threading import Lock
from typing import Literal

from PIL import Image
from pydantic import ConfigDict, Field

from .contracts import Contract, Name

MAX_JPEG_BYTES = 1024 * 1024
MAX_JPEG_PIXELS = 4 * 1024 * 1024
MAX_JPEG_SIDE = 4096
MAX_FUTURE_S = 0.5
HISTORY = 2400

Status = Literal["fresh", "stale", "missing"]


class SensorSource(Contract):
    """One configured instrument or camera."""

    model_config = ConfigDict(frozen=True)

    id: Name
    kind: Literal["scalar", "camera"] = "scalar"
    label: str = Field(min_length=1, max_length=128)
    unit: str = Field(default="", max_length=32)
    zone: Name | None = None
    provenance: Literal["simulated", "recorded", "live"] = "live"
    max_age_s: float = Field(default=5.0, gt=0)
    # Crossing either threshold wakes the agent.
    alarm_above: float | None = None
    alarm_below: float | None = None


@dataclass(frozen=True, slots=True)
class Reading:
    """A source's latest state. ``value`` survives going stale; ``jpeg`` does not."""

    source: SensorSource
    status: Status
    value: float | None = None
    captured_at: float | None = None
    age_s: float | None = None
    size: tuple[int, int] | None = None
    jpeg: bytes | None = None

    def view(self) -> dict:
        data = {**self.source.model_dump(exclude_none=True), "status": self.status}
        if self.age_s is not None:
            data |= {"age_s": round(self.age_s, 2), "captured_at": self.captured_at}
        if self.value is not None:
            data["value"] = self.value
        if self.size is not None:
            data["size"] = list(self.size)
        return data


@dataclass(slots=True)
class _Channel:
    source: SensorSource
    owner: str
    captured_at: float = -math.inf
    received: float = 0.0  # Local monotonic clock.
    lag: float = 0.0
    value: float | None = None
    jpeg: bytes | None = None
    size: tuple[int, int] | None = None
    history: deque[tuple[float, float]] = field(default_factory=lambda: deque(maxlen=HISTORY))


def _jpeg_size(jpeg: bytes) -> tuple[int, int]:
    if not isinstance(jpeg, bytes) or not 0 < len(jpeg) <= MAX_JPEG_BYTES:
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
    return width, height


class SensorStore:
    """Latest sample and recent history per source. Updates and reads are atomic."""

    def __init__(
        self,
        sources: Iterable[SensorSource] = (),
        *,
        clock: Callable[[], float] = time.time,
        monotonic: Callable[[], float] = time.monotonic,
    ) -> None:
        self._channels: dict[str, _Channel] = {}
        self._clock, self._monotonic = clock, monotonic
        self._lock = Lock()
        self.configure(sources)

    def configure(self, sources: Iterable[SensorSource], *, owner: str = "default") -> None:
        """Replace every source belonging to ``owner``."""
        added = {source.id: _Channel(source, owner) for source in sources}
        with self._lock:
            kept = {k: c for k, c in self._channels.items() if c.owner != owner}
            if clash := kept.keys() & added.keys():
                raise ValueError(f"Duplicate sensor source ID: {sorted(clash)}")
            self._channels = kept | added

    def put(self, source_id: str, value: float, captured_at: float | None = None) -> None:
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError("A scalar reading must be a number")
        if not math.isfinite(value):
            raise ValueError("A scalar reading must be finite")
        with self._lock:
            channel = self._stamp(source_id, "scalar", captured_at)
            channel.value = float(value)
            channel.history.append((channel.received - channel.lag, channel.value))

    def put_frame(self, source_id: str, jpeg: bytes, captured_at: float | None = None) -> None:
        self._require(source_id, "camera")
        size = _jpeg_size(jpeg)
        with self._lock:
            channel = self._stamp(source_id, "camera", captured_at)
            channel.jpeg, channel.size = jpeg, size

    def read(self, source_id: str) -> Reading:
        with self._lock:
            return self._read(self._require(source_id), self._monotonic())

    def readings(self) -> list[Reading]:
        with self._lock:
            now = self._monotonic()
            return [self._read(channel, now) for channel in self._channels.values()]

    def window(self, source_id: str, seconds: float, points: int = 24) -> dict:
        """Summarize recent history so an agent can see a trend, not only the last value."""
        if not 0 < seconds <= 3600:
            raise ValueError("window_s must be between 0 and 3600")
        with self._lock:
            channel = self._require(source_id, "scalar")
            now = self._monotonic()
            samples = [(now - at, value) for at, value in channel.history if now - at <= seconds]
        if not samples:
            return {"window_s": seconds, "samples": 0}
        values = [value for _, value in samples]
        step = max(1, math.ceil(len(samples) / points))
        series = []
        for start in range(0, len(samples), step):
            chunk = samples[start : start + step]
            series.append(
                {
                    "s_ago": round(sum(age for age, _ in chunk) / len(chunk), 1),
                    "mean": round(sum(v for _, v in chunk) / len(chunk), 3),
                }
            )
        return {
            "window_s": seconds,
            "samples": len(samples),
            "min": min(values),
            "max": max(values),
            "mean": round(sum(values) / len(values), 3),
            "series": series,
        }

    def _require(self, source_id: str, kind: str | None = None) -> _Channel:
        channel = self._channels.get(source_id)
        if channel is None:
            raise ValueError(f"Unknown sensor source: {source_id}")
        if kind is not None and channel.source.kind != kind:
            raise ValueError(f"{source_id} is not a {kind} source")
        return channel

    def _stamp(self, source_id: str, kind: str, captured_at: float | None) -> _Channel:
        """Accept only samples newer than the last one, and never from the future."""
        channel = self._require(source_id, kind)
        now = self._clock()
        captured_at = now if captured_at is None else captured_at
        if isinstance(captured_at, bool) or not isinstance(captured_at, (int, float)):
            raise ValueError("Capture time must be Unix seconds")
        if not math.isfinite(captured_at) or captured_at < 0:
            raise ValueError("Capture time must be finite, nonnegative Unix seconds")
        if captured_at > now + MAX_FUTURE_S:
            raise ValueError("Capture time is too far in the future")
        if captured_at <= channel.captured_at:
            raise ValueError("Capture time must be newer than the last accepted sample")
        channel.captured_at = float(captured_at)
        channel.received = self._monotonic()
        channel.lag = max(0.0, now - captured_at)
        return channel

    @staticmethod
    def _read(channel: _Channel, now: float) -> Reading:
        source = channel.source
        if channel.captured_at == -math.inf:
            return Reading(source, "missing")
        # Age on the monotonic clock, so a wall-clock correction cannot revive old data.
        age = channel.lag + now - channel.received
        fresh = age < source.max_age_s
        return Reading(
            source,
            "fresh" if fresh else "stale",
            channel.value,
            channel.captured_at,
            age,
            channel.size,
            channel.jpeg if fresh else None,
        )
