"""Shared ephemeral loopback ASGI and MCP server helpers for benchmark harnesses."""

from __future__ import annotations

import asyncio
import socket
from collections.abc import AsyncIterator, Callable
from contextlib import asynccontextmanager
from typing import Any

import uvicorn
from mcp.server.fastmcp import FastMCP


@asynccontextmanager
async def serve_asgi(
    app: Any,
    *,
    startup_timeout_s: float = 10,
    shutdown_timeout_s: float | None = None,
    graceful_shutdown_s: float | None = 2,
    on_shutdown: Callable[[], None] | None = None,
) -> AsyncIterator[str]:
    """Run an ASGI app on a random loopback port and yield its base http:// URL."""
    config_kwargs: dict[str, Any] = {"log_level": "error"}
    if graceful_shutdown_s is not None:
        config_kwargs["timeout_graceful_shutdown"] = graceful_shutdown_s
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        url = f"http://127.0.0.1:{sock.getsockname()[1]}"
        server = uvicorn.Server(uvicorn.Config(app, **config_kwargs))
        task = asyncio.create_task(server.serve(sockets=[sock]))
        try:
            async with asyncio.timeout(startup_timeout_s):
                while not server.started:
                    if task.done():
                        await task
                        raise RuntimeError("Loopback server failed to start")
                    await asyncio.sleep(0.01)
            yield url
        finally:
            if on_shutdown is not None:
                on_shutdown()
            server.should_exit = True
            if shutdown_timeout_s is None:
                await task
            else:
                await asyncio.wait_for(task, timeout=shutdown_timeout_s)


@asynccontextmanager
async def serve_mcp(
    mcp: FastMCP,
    *,
    startup_timeout_s: float = 10,
    on_shutdown: Callable[[], None] | None = None,
) -> AsyncIterator[str]:
    """Serve a Streamable HTTP FastMCP app on loopback and yield its /mcp endpoint URL."""
    async with serve_asgi(
        mcp.streamable_http_app(),
        startup_timeout_s=startup_timeout_s,
        on_shutdown=on_shutdown,
    ) as base_url:
        yield f"{base_url}/mcp"
