"""Exercise the real offscreen renderer and scene worker."""

import io
import sys
import threading

import mujoco
import numpy as np
import pytest
from PIL import Image

from rharness.fleet import Fleet
from rharness.relay import RelayBackend
from rharness.sim import CAMERA


async def test_shuffling_restores_the_camera_image():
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

    class TracedRenderer(mujoco.Renderer):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, **kwargs)
            self.opened = True
            events.append(("open", threading.current_thread()))

        def render(self):
            events.append(("render", threading.current_thread()))
            return super().render()

        def close(self):
            if getattr(self, "opened", False):
                events.append(("close", threading.current_thread()))
                self.opened = False
            super().close()

    monkeypatch.setattr(mujoco, "Renderer", TracedRenderer)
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


@pytest.mark.skipif(sys.platform != "darwin", reason="CGL is specific to macOS")
async def test_macos_rejects_a_preloaded_window_backend(monkeypatch):
    from mujoco import cgl, glfw

    assert mujoco.GLContext is cgl.GLContext
    monkeypatch.setattr(mujoco, "GLContext", glfw.GLContext)
    with pytest.raises(RuntimeError, match="MUJOCO_GL=cgl"):
        await Fleet(RelayBackend(seed=7)).start()
