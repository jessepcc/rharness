"""Offscreen RGB cameras. All calls, including close(), run on one scene worker."""

import ctypes
import logging
import sys
from contextlib import ExitStack

import mujoco as mj
import numpy as np


def create_renderer(model, *, height: int, width: int):
    if sys.platform != "darwin":
        return mj.Renderer(model, height=height, width=width)

    from mujoco.cgl import GLContext, cgl

    # MuJoCo chooses its backend at import. GLFW uses AppKit on the main thread.
    if getattr(mj, "GLContext", None) is not GLContext:
        raise RuntimeError("The macOS scene worker requires MUJOCO_GL=cgl before import")
    try:
        return mj.Renderer(model, height=height, width=width)
    except cgl.CGLError as exc:
        # The bindings expose the CGL error string, but no numeric error code.
        if str(exc) != "invalid pixel format":
            raise
        logging.getLogger(__name__).warning(
            "No accelerated CGL pixel format. Using Apple's software renderer."
        )
        return _SoftwareRenderer(model, height, width)


class _SoftwareRenderer:
    """Use MuJoCo's rendering API with a CPU context on Macs without a virtual GPU."""

    def __init__(self, model, height, width):
        from mujoco.cgl import cgl

        # Apple's CGLRenderers.h defines kCGLRendererGenericFloatID.
        attributes = (ctypes.c_int * 3)(cgl.CGLPixelFormatAttribute.CGLPFARendererID, 0x20400, 0)
        pixel_format = cgl.CGLPixelFormatObj()
        context = cgl.CGLContextObj()
        count = cgl.GLint()
        cgl.CGLChoosePixelFormat(attributes, ctypes.byref(pixel_format), ctypes.byref(count))
        try:
            cgl.CGLCreateContext(pixel_format, 0, ctypes.byref(context))
        finally:
            cgl.CGLReleasePixelFormat(pixel_format)

        with ExitStack() as resources:
            resources.callback(cgl.CGLReleaseContext, context)
            cgl.CGLSetCurrentContext(context)
            resources.callback(cgl.CGLSetCurrentContext, None)
            self._graphics = mj.MjrContext(model, mj.mjtFontScale.mjFONTSCALE_150.value)
            resources.callback(self._graphics.free)
            mj.mjr_setBuffer(mj.mjtFramebuffer.mjFB_OFFSCREEN, self._graphics)
            if width > self._graphics.offWidth or height > self._graphics.offHeight:
                raise ValueError("Camera exceeds the MuJoCo offscreen framebuffer")
            self._model = model
            self._viewport = mj.MjrRect(0, 0, width, height)
            self._scene = mj.MjvScene(model, maxgeom=10000)
            self._option = mj.MjvOption()
            self._camera = mj.MjvCamera()
            self._camera.type = mj.mjtCamera.mjCAMERA_FIXED
            self._resources = resources.pop_all()

    def update_scene(self, data, camera: str):
        self._camera.fixedcamid = self._model.camera(camera).id
        mj.mjv_updateScene(
            self._model, data, self._option, None, self._camera, mj.mjtCatBit.mjCAT_ALL, self._scene
        )

    def render(self):
        view = self._viewport
        rgb = np.empty((view.height, view.width, 3), dtype=np.uint8)
        mj.mjr_render(view, self._scene, self._graphics)
        mj.mjr_readPixels(rgb, None, view, self._graphics)
        return np.flipud(rgb)

    def close(self):
        self._resources.close()
