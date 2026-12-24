"""Exercise the real offscreen renderer on its worker thread, including the software fallback."""

import io
import os
import sys
import threading

import numpy as np
import pytest
from PIL import Image

if sys.platform == "darwin":
    os.environ.setdefault("MUJOCO_GL", "cgl")

import mujoco

from rharness.fleet import Fleet
from rharness.rendering import Renderer
from rharness.sim.backend import SimBackend

macos = pytest.mark.skipif(sys.platform != "darwin", reason="CGL is specific to macOS")


@pytest.mark.parametrize("software", [False, pytest.param(True, marks=macos)])
async def test_a_reloaded_incident_restores_the_camera_image(monkeypatch, tmp_path, software):
    if software:
        from mujoco import cgl

        def unavailable(*args, **kwargs):
            raise cgl.cgl.CGLError("invalid pixel format")

        monkeypatch.setattr(cgl, "GLContext", unavailable)
        monkeypatch.setattr(mujoco, "GLContext", unavailable)
    backend = SimBackend(seed=7, roster={"scout": 1})
    fleet = Fleet(backend)

    async def frame():
        jpeg = await backend._run(backend._scene.jpeg, "overview", (480, 270))
        with Image.open(io.BytesIO(jpeg)) as image:
            return np.asarray(image, dtype=float)

    await fleet.start()
    try:
        initial = await frame()
        assert initial.shape == (270, 480, 3) and initial.std() > 15
        await backend.new_incident(19)
        assert np.abs(await frame() - initial).mean() > 0.3
        await backend.new_incident(7)
        restored = await frame()
        # Kept by pytest if the comparison fails.
        both = np.hstack([initial, restored]).astype(np.uint8)
        Image.fromarray(both).save(tmp_path / "before_and_after.png")
        # A valid JPEG can still be a black or corrupted framebuffer.
        assert np.abs(restored - initial).mean() < 0.3
    finally:
        await fleet.close()


async def test_one_worker_thread_owns_every_gl_context(monkeypatch):
    events = []
    for name in ("__init__", "render", "close"):
        original = getattr(Renderer, name)

        def traced(self, *args, _name=name, _original=original, **kwargs):
            events.append((_name, threading.current_thread()))
            return _original(self, *args, **kwargs)

        monkeypatch.setattr(Renderer, name, traced)
    backend = SimBackend(seed=7, roster={"scout": 1})
    fleet = Fleet(backend)
    await fleet.start()
    try:
        await fleet.capture("scout_1", "mast")
        await backend.new_incident(19)
    finally:
        await fleet.close()
    names = [name for name, _ in events]
    # The old context is released before the next one opens.
    assert [n for n in names if n != "render"] == ["__init__", "close"] * 2 and "render" in names
    worker = events[0][1]
    assert all(thread is worker for _, thread in events)
    assert worker is not threading.main_thread() and not worker.is_alive()


@macos
async def test_macos_rejects_a_preloaded_window_backend(monkeypatch):
    from mujoco import glfw

    monkeypatch.setattr(mujoco, "GLContext", glfw.GLContext)
    with pytest.raises(RuntimeError, match="MUJOCO_GL=cgl"):
        await Fleet(SimBackend(seed=7, roster={"scout": 1})).start()


@macos
async def test_macos_propagates_other_context_errors(monkeypatch):
    from mujoco import cgl

    def invalid(*args, **kwargs):
        raise cgl.cgl.CGLError("invalid context")

    monkeypatch.setattr(cgl, "GLContext", invalid)
    monkeypatch.setattr(mujoco, "GLContext", invalid)
    with pytest.raises(cgl.cgl.CGLError, match="invalid context"):
        await Fleet(SimBackend(seed=7, roster={"scout": 1})).start()
