"""Exercise the real offscreen renderer and scene worker."""

import io
import sys
import threading

import mujoco
import numpy as np
import pytest
from PIL import Image

from rharness import rendering
from rharness.fleet import Fleet
from rharness.relay import RelayBackend
from rharness.sim import CAMERA

macos = pytest.mark.skipif(sys.platform != "darwin", reason="CGL is specific to macOS")


@pytest.mark.parametrize("software", [False, pytest.param(True, marks=macos)])
async def test_shuffling_restores_the_camera_image(monkeypatch, software):
    if software:
        from mujoco.cgl import cgl

        def unavailable(*args, **kwargs):
            raise cgl.CGLError("invalid pixel format")

        monkeypatch.setattr(mujoco, "Renderer", unavailable)

    backend = RelayBackend(seed=7)
    fleet = Fleet(backend)

    def frame():
        jpeg = fleet.snapshot(next(iter(fleet.robots)), CAMERA)
        with Image.open(io.BytesIO(jpeg)) as image:
            assert image.size == (backend.width, backend.height)
            return np.asarray(image, dtype=float)

    await fleet.start()
    try:
        initial = frame()
        assert initial.std() > 15
        await backend.shuffle(19)
        assert np.abs(frame() - initial).mean() > 1
        await backend.shuffle(7)
        # A valid JPEG can still be a black or corrupted framebuffer.
        assert np.abs(frame() - initial).mean() < 1
    finally:
        await fleet.close()


async def test_renderer_lifetime_is_serial_on_the_scene_worker(monkeypatch):
    events = []
    create_renderer = rendering.create_renderer

    class TracedRenderer:
        def __init__(self, *args, **kwargs):
            self.renderer = create_renderer(*args, **kwargs)
            events.append(("open", threading.current_thread()))

        def update_scene(self, data, camera):
            self.renderer.update_scene(data, camera)

        def render(self):
            events.append(("render", threading.current_thread()))
            return self.renderer.render()

        def close(self):
            events.append(("close", threading.current_thread()))
            self.renderer.close()

    monkeypatch.setattr(rendering, "create_renderer", TracedRenderer)
    backend = RelayBackend(seed=7)
    fleet = Fleet(backend)
    await fleet.start()
    try:
        await backend.shuffle(19)
    finally:
        await fleet.close()
    assert [event for event, _ in events] == ["open", "render", "close"] * 2
    worker = events[0][1]
    assert all(thread is worker for _, thread in events)
    assert worker is not threading.main_thread() and not worker.is_alive()


@macos
async def test_macos_rejects_a_preloaded_window_backend(monkeypatch):
    from mujoco import cgl, glfw

    assert mujoco.GLContext is cgl.GLContext
    monkeypatch.setattr(mujoco, "GLContext", glfw.GLContext)
    with pytest.raises(RuntimeError, match="MUJOCO_GL=cgl"):
        await Fleet(RelayBackend(seed=7)).start()


@macos
async def test_macos_propagates_other_context_errors(monkeypatch):
    from mujoco.cgl import cgl

    def invalid(*args, **kwargs):
        raise cgl.CGLError("invalid context")

    monkeypatch.setattr(mujoco, "Renderer", invalid)
    with pytest.raises(cgl.CGLError, match="invalid context"):
        await Fleet(RelayBackend(seed=7)).start()
