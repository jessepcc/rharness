"""Ordinary Python policies over Streamable HTTP MCP. Never replay a motion on error."""

import base64
from collections.abc import AsyncIterator
from contextlib import asynccontextmanager

import httpx
from mcp import ClientSession
from mcp.client.streamable_http import streamable_http_client
from mcp.types import CallToolResult, ImageContent, TextContent


class ToolError(RuntimeError):
    def __init__(self, result: CallToolResult):
        self.result = result
        super().__init__(" ".join(c.text for c in result.content if isinstance(c, TextContent)))


class RobotClient:
    def __init__(self, session: ClientSession):
        self.session = session
        self.history: list[tuple[str, dict, CallToolResult]] = []

    async def invoke(self, name: str, **arguments) -> CallToolResult:
        """Retain each complete MCP receipt, including errors and image content."""
        result = await self.session.call_tool(name, arguments)
        self.history.append((name, arguments, result))
        if result.isError:
            raise ToolError(result)
        return result

    async def call(self, name: str, **arguments) -> dict:
        result = await self.invoke(name, **arguments)
        if result.structuredContent is None:
            raise ValueError("No structured content. Inspect history before proceeding.")
        return result.structuredContent

    async def image(self, name: str, **arguments) -> bytes:
        result = await self.invoke(name, **arguments)
        images = [c for c in result.content if isinstance(c, ImageContent)]
        if len(images) != 1:
            raise ValueError("Expected one fresh image. Inspect history before proceeding.")
        return base64.b64decode(images[0].data, validate=True)


@asynccontextmanager
async def connect(url: str) -> AsyncIterator[RobotClient]:
    """Open an MCP session for one policy. Transport failures propagate without retry."""
    async with (
        httpx.AsyncClient(trust_env=False, timeout=30) as http,
        streamable_http_client(url, http_client=http) as (read, write, _),
        ClientSession(read, write) as session,
    ):
        await session.initialize()
        yield RobotClient(session)
