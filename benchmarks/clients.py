"""Local CLI adapters. Only the isolated relay server is approved for this invocation."""

import asyncio
import json
from pathlib import Path
from tempfile import TemporaryDirectory

MODELS = {
    "codex": "gpt-6.2-sol",
    "claude": "claude-sonnet-5-5",
    "agy": "gemini-4-neon-medium",
}


def command(
    agent: str, model: str, url: str, prompt: str, cwd: Path, *, effort: str = "medium"
) -> list[str]:
    if effort not in ("medium", "max"):
        raise ValueError(f"Unsupported benchmark effort: {effort}")
    if agent == "codex":
        return [
            "codex",
            "exec",
            "--ephemeral",
            "--ignore-user-config",
            "--skip-git-repo-check",
            "-s",
            "read-only",
            "--json",
            "-m",
            model,
            "-c",
            f'model_reasoning_effort="{effort}"',
            "-c",
            f'mcp_servers.relaylab.url="{url}"',
            "-c",
            'mcp_servers.relaylab.default_tools_approval_mode="approve"',
            prompt,
        ]
    if agent == "claude":
        config = {"mcpServers": {"relaylab": {"type": "http", "url": url}}}
        return [
            "claude",
            "-p",
            "--no-session-persistence",
            "--output-format",
            "json",
            "--model",
            model,
            "--effort",
            effort,
            "--tools",
            "",
            "--strict-mcp-config",
            "--mcp-config",
            json.dumps(config),
            "--allowedTools",
            "mcp__relaylab",
            "--",
            prompt,
        ]
    if agent != "agy":
        raise ValueError(f"Unknown client: {agent}")
    if effort != "medium":
        raise ValueError("Antigravity selects effort through its model identifier")
    config = {"mcpServers": {"relaylab": {"serverUrl": url}}}
    (cwd / ".agents").mkdir()
    (cwd / ".agents/mcp_config.json").write_text(json.dumps(config))
    permissions = {
        "allow": ["mcp(relaylab/*)"],
        "deny": ["command(*)", "write_file(*)", "read_url(*)", "execute_url(*)"],
    }
    return [
        "agy",
        "--settings",
        json.dumps({"permissions": permissions}),
        "--output-format",
        "json",
        "--model",
        model,
        "-p",
        prompt,
    ]


def response(agent: str, stdout: str) -> tuple[str, dict]:
    """Keep the final answer and aggregate usage, never the private session transcript."""
    if agent == "codex":
        answer, usage = "", {}
        for line in stdout.splitlines():
            event = json.loads(line)
            item = event.get("item", {})
            if event["type"] == "item.completed" and item["type"] == "agent_message":
                answer = item["text"]
            if event["type"] == "turn.completed":
                usage = event["usage"]
        return answer, usage
    data = json.loads(stdout)
    return data.get("result" if agent == "claude" else "response", ""), data.get("usage", {})


async def invoke(
    agent: str, model: str, url: str, prompt: str, limit_s: float | None, *, effort: str = "medium"
) -> dict:
    with TemporaryDirectory(prefix="relaylab-") as tmp:
        cmd = command(agent, model, url, prompt, Path(tmp), effort=effort)
        proc = await asyncio.create_subprocess_exec(
            *cmd,
            cwd=tmp,
            stdin=asyncio.subprocess.DEVNULL,
            stdout=asyncio.subprocess.PIPE,
        )
        try:
            async with asyncio.timeout(limit_s):
                stdout, _ = await proc.communicate()
        except TimeoutError:
            return {"error": "timeout"}
        finally:
            if proc.returncode is None:
                proc.kill()
                await proc.wait()
        try:
            answer, usage = response(agent, stdout.decode())
        except (ValueError, KeyError, TypeError):
            return {"error": "invalid CLI response", "exit": proc.returncode}
        return {
            "exit": proc.returncode,
            "answer": answer,
            "usage": {
                k: v for k, v in usage.items() if k.endswith("_tokens") and isinstance(v, int)
            },
        }
