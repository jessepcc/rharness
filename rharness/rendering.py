"""Offscreen cameras on one GL context. Every call, including close(), runs on one thread."""

from __future__ import annotations

import ctypes
import logging
import sys

import mujoco as mj
import numpy as np


class _SoftwareContext:
    """Apple's CPU renderer, for Macs without an accelerated pixel format such as CI hosts."""

    def __init__(self) -> None:
        from mujoco.cgl import cgl

        # Apple's CGLRenderers.h defines kCGLRendererGenericFloatID as 0x20400.
        attributes = (ctypes.c_int * 3)(cgl.CGLPixelFormatAttribute.CGLPFARendererID, 0x20400, 0)
        pixel_format = cgl.CGLPixelFormatObj()
        count = cgl.GLint()
        self._cgl, self._context = cgl, cgl.CGLContextObj()
        cgl.CGLChoosePixelFormat(attributes, ctypes.byref(pixel_format), ctypes.byref(count))
        try:
            cgl.CGLCreateContext(pixel_format, 0, ctypes.byref(self._context))
        finally:
            cgl.CGLReleasePixelFormat(pixel_format)

    def make_current(self) -> None:
        self._cgl.CGLSetCurrentContext(self._context)

    def free(self) -> None:
        self._cgl.CGLSetCurrentContext(None)
        self._cgl.CGLReleaseContext(self._context)


def _gl_context(width: int, height: int):
    if sys.platform != "darwin":
        return mj.GLContext(width, height)
    from mujoco.cgl import GLContext, cgl

    # MuJoCo chooses its backend at import. GLFW would need AppKit on the main thread.
    if getattr(mj, "GLContext", None) is not GLContext:
        raise RuntimeError("The macOS scene worker requires MUJOCO_GL=cgl before import")
    try:
        return GLContext(width, height)
    except cgl.CGLError as exc:
        # The bindings expose the CGL error string, but no numeric error code.
        if str(exc) != "invalid pixel format":
            raise
        logging.getLogger(__name__).warning(
            "No accelerated CGL pixel format. Using Apple's software renderer."
        )
        return _SoftwareContext()


class Renderer:
    """Render any fixed camera at any size up to the model's offscreen buffer."""

    def __init__(self, model: mj.MjModel) -> None:
        self._model = model
        self._gl = _gl_context(model.vis.global_.offwidth, model.vis.global_.offheight)
        self._graphics = None
        try:
            self._gl.make_current()
            self._graphics = mj.MjrContext(model, mj.mjtFontScale.mjFONTSCALE_150.value)
            mj.mjr_setBuffer(mj.mjtFramebuffer.mjFB_OFFSCREEN, self._graphics)
        except BaseException:
            self.close()
            raise
        self._scene = mj.MjvScene(model, maxgeom=2000)
        self._option = mj.MjvOption()
        self._option.geomgroup[3] = 0  # Collision hulls.
        self._camera = mj.MjvCamera()
        self._camera.type = mj.mjtCamera.mjCAMERA_FIXED

    def render(self, data: mj.MjData, camera: str, size: tuple[int, int], *, depth: bool = False):
        """Return RGB pixels, or ``(rgb, metres)`` with ``depth``. Both come from one pass."""
        width, height = size
        if width > self._graphics.offWidth or height > self._graphics.offHeight:
            raise ValueError("Camera exceeds the MuJoCo offscreen framebuffer")
        self._gl.make_current()
        self._camera.fixedcamid = self._model.camera(camera).id
        mj.mjv_updateScene(
            self._model, data, self._option, None, self._camera, mj.mjtCatBit.mjCAT_ALL, self._scene
        )
        view = mj.MjrRect(0, 0, width, height)
        rgb = np.empty((height, width, 3), dtype=np.uint8)
        raw = np.empty((height, width), dtype=np.float32) if depth else None
        mj.mjr_render(view, self._scene, self._graphics)
        mj.mjr_readPixels(rgb, raw, view, self._graphics)
        if raw is None:
            return np.flipud(rgb)
        extent = self._model.stat.extent
        near, far = (extent * v for v in (self._model.vis.map.znear, self._model.vis.map.zfar))
        return np.flipud(rgb), np.flipud(near / (1 - raw * (1 - near / far)))

    def close(self) -> None:
        if self._gl is not None:
            self._gl.make_current()
            if self._graphics is not None:
                self._graphics.free()
                self._graphics = None
            self._gl.free()
            self._gl = None


def optical_depth(
    model: mj.MjModel,
    data: mj.MjData,
    camera: str,
    depth: np.ndarray,
    position: np.ndarray,
    sigma: np.ndarray,
    mass: np.ndarray,
    scale: int = 4,
) -> np.ndarray:
    """Line-of-sight gas density of Gaussian puffs, hidden wherever a surface is nearer.

    Works at ``1/scale`` resolution, which is ample for smoke, and returns one value per pixel.
    """
    height, width = depth.shape
    near = depth[scale // 2 :: scale, scale // 2 :: scale]
    rows, cols = near.shape
    total = np.zeros((rows, cols), dtype=np.float32)
    view = data.camera(camera)
    local = (position - view.xpos) @ view.xmat.reshape(3, 3)
    focal = rows / (2 * np.tan(np.radians(model.camera(camera).fovy[0]) / 2))
    for (x, y, z), spread, amount in zip(local, sigma, mass, strict=True):
        distance = -z
        if distance < 0.2:
            continue
        u, v = cols / 2 + focal * x / distance, rows / 2 - focal * y / distance
        blur = max(0.6, focal * spread / distance)
        left, right = max(0, int(u - 3 * blur)), min(cols, int(u + 3 * blur) + 2)
        top, bottom = max(0, int(v - 3 * blur)), min(rows, int(v + 3 * blur) + 2)
        if left >= right or top >= bottom:
            continue
        across = np.exp(-((np.arange(left, right) - u) ** 2) / (2 * blur**2))
        down = np.exp(-((np.arange(top, bottom) - v) ** 2) / (2 * blur**2))
        visible = near[top:bottom, left:right] > distance - spread
        total[top:bottom, left:right] += amount / spread**2 * np.outer(down, across) * visible
    # Bilinear enlargement keeps the plume smooth.
    row = np.clip((np.arange(height) + 0.5) / scale - 0.5, 0, rows - 1)
    col = np.clip((np.arange(width) + 0.5) / scale - 0.5, 0, cols - 1)
    r0, c0 = row.astype(int), col.astype(int)
    r1, c1 = np.minimum(r0 + 1, rows - 1), np.minimum(c0 + 1, cols - 1)
    fr, fc = (row - r0)[:, None], (col - c0)[None]
    upper = total[r0][:, c0] * (1 - fc) + total[r0][:, c1] * fc
    lower = total[r1][:, c0] * (1 - fc) + total[r1][:, c1] * fc
    return upper * (1 - fr) + lower * fr
