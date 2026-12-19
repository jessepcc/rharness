"""Trusted, local sensor ingress for interactive environments."""

import asyncio

from fastapi import FastAPI, HTTPException, Request
from pydantic import ValidationError

from .sensors import MAX_JPEG_BYTES, SensorStore, WifiOccupancy


async def _body(request: Request, media_type: str, limit: int) -> bytes:
    if request.headers.get("content-type", "").partition(";")[0].strip().lower() != media_type:
        raise HTTPException(415, f"Expected {media_type}")
    data = bytearray()
    async for chunk in request.stream():
        if len(data) + len(chunk) > limit:
            raise HTTPException(413, "Sensor sample too large")
        data.extend(chunk)
    return bytes(data)


def install_ingress(app: FastAPI, sensors: SensorStore) -> None:
    @app.put("/sensors/{source_id}/jpeg")
    async def frame(source_id: str, captured_at: float, request: Request):
        body = await _body(request, "image/jpeg", MAX_JPEG_BYTES)
        sample = await asyncio.to_thread(sensors.put_camera, source_id, captured_at, body)
        return sample.metadata

    @app.put("/sensors/{source_id}/occupancy")
    async def occupancy(source_id: str, captured_at: float, request: Request):
        body = await _body(request, "application/json", 1024)
        try:
            reading = WifiOccupancy.model_validate_json(body)
        except ValidationError as exc:
            raise HTTPException(422, "Invalid Wi-Fi occupancy sample") from exc
        return sensors.put_wifi(source_id, captured_at, reading).metadata
