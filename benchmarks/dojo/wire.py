"""Single-environment RoboDojo policy adapter for the upstream WebSocket server.

Add the RoboDojo checkout and its pinned XPolicyLab submodule to PYTHONPATH.
The official server owns the MessagePack codec, image decoding, retry cache and
inference lock. Only run with a trusted simulator on the same machine.
"""

import asyncio
import inspect
from collections.abc import AsyncIterator, Awaitable, Callable
from contextlib import asynccontextmanager
from typing import Any, Literal, Protocol

import numpy as np

POLL_INTERVAL_S = 20


class Policy(Protocol):
    def reset(self) -> None | Awaitable[None]: ...

    def predict(self, obs: dict) -> list[dict] | None | Awaitable[list[dict] | None]: ...


async def _invoke(method: Callable, *args: Any) -> Any:
    # Keep WebSocket pings responsive during blocking inference.
    if inspect.iscoroutinefunction(method):
        return await method(*args)
    result = await asyncio.to_thread(method, *args)
    return await result if inspect.isawaitable(result) else result


def _vectors(values: dict, schema: dict[str, int]) -> None:
    if not isinstance(values, dict) or not schema.keys() <= values.keys():
        raise ValueError(f"Expected robot fields {list(schema)}")
    for key, width in schema.items():
        vector = np.asarray(values[key])
        if (
            vector.shape != (width,)
            or vector.dtype.kind not in "iuf"
            or not np.isfinite(vector).all()
        ):
            raise ValueError(f"Expected {width} finite values for {key}")
        if key.endswith("_ee_pose") and np.linalg.norm(vector[3:]) <= 1e-6:
            raise ValueError(f"Invalid quaternion in {key}")


class _Model:
    """Expose only the methods used by XPolicyLab's single-env deploy loop."""

    def __init__(self, policy: Policy, schema: dict[str, int]) -> None:
        self._policy = policy
        self._schema = schema
        self._ready = False
        self._obs: dict | None = None
        self._pending: asyncio.Task | None = None

    async def reset(self) -> dict | None:
        if self._pending is not None:
            self._pending.cancel()
            await asyncio.gather(self._pending, return_exceptions=True)
            self._pending = None
        self._ready = False
        self._obs = None
        await _invoke(self._policy.reset)
        self._ready = True
        if getattr(self._policy, "closed_loop", False):
            return {"closed_loop": True}
        return None

    async def update_obs(self, obs: dict) -> None:
        if self._pending is not None:
            raise ValueError("Cannot advance the simulator during a pending decision")
        self._obs = None
        if not self._ready:
            raise ValueError("Reset the policy before sending observations")
        if not isinstance(obs, dict) or obs.get("env_idx", 0) != 0:
            raise ValueError("Expected a single environment at index 0")
        _vectors(obs.get("state"), self._schema)
        if not isinstance(obs.get("vision"), dict) or not obs["vision"]:
            raise ValueError("Missing camera observations")
        for name, camera in obs["vision"].items():
            rgb = camera.get("color") if isinstance(camera, dict) else None
            if (
                not isinstance(rgb, np.ndarray)
                or rgb.dtype != np.uint8
                or rgb.ndim != 3
                or rgb.shape[-1] != 3
                or not rgb.size
            ):
                raise ValueError(f"Invalid RGB image for {name}")
        # A multi-step chunk generates intermediate frames before the next prediction.
        observe = getattr(self._policy, "observe", None)
        if observe is not None:
            await _invoke(observe, obs)
        self._obs = obs

    async def poll_action(self, terminal: bool = False) -> dict[str, Any]:
        """Keep one prediction alive across short WebSocket requests while physics is paused."""
        if self._pending is None:
            self._pending = asyncio.create_task(
                self._end_episode() if terminal else self.get_action()
            )
        done, _ = await asyncio.wait({self._pending}, timeout=POLL_INTERVAL_S)
        if not done:
            return {"pending": True}
        task, self._pending = self._pending, None
        return {"pending": False, "actions": task.result()}

    async def _end_episode(self) -> None:
        """Forward a terminal observation without asking for another action."""
        if self._obs is None:
            raise ValueError("Expected a fresh terminal observation")
        obs, self._obs = self._obs, None
        await _invoke(self._policy.end_episode, obs)

    async def get_action(self) -> list[dict[str, Any]] | None:
        if self._obs is None:
            raise ValueError("A fresh observation is required")
        obs, self._obs = self._obs, None
        chunk = await _invoke(self._policy.predict, obs)
        if chunk is None:
            return None  # Explicit give-up or end of plan, never a task result.
        if not isinstance(chunk, list) or not chunk:
            raise ValueError("Expected a non-empty action chunk")
        for step in chunk:
            _vectors(step, self._schema)
            if step.keys() != self._schema.keys():
                raise ValueError("Unexpected action fields")
        return chunk


@asynccontextmanager
async def serve_policy(
    policy: Policy, *, action_type: Literal["joint", "ee"] = "joint", port: int = 0
) -> AsyncIterator[str]:
    """Yield a loopback ws:// URL for one evaluation with arx_x5.yml."""
    from client_server.ws.model_server import PolicyServer, PolicyServerConfig
    from XPolicyLab.utils.process_data import get_robot_action_dim_info, get_robot_state_schema

    schema = get_robot_state_schema(action_type, get_robot_action_dim_info("arx_x5"))
    server = PolicyServer(_Model(policy, schema), PolicyServerConfig(host="127.0.0.1", port=port))
    await server.start()
    try:
        yield server.url
    finally:
        await server.stop()
