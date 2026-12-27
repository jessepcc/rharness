# Connecting an agent

Start the server with `make demo`. The endpoint is `http://127.0.0.1:8000/mcp`: Streamable HTTP, loopback only, no login.

| Client | Setup |
| --- | --- |
| Claude Code | `claude mcp add --transport http --scope local rharness http://127.0.0.1:8000/mcp` |
| Codex | `codex mcp add rharness --url http://127.0.0.1:8000/mcp` |
| Antigravity | Put `{"mcpServers": {"rharness": {"serverUrl": "http://127.0.0.1:8000/mcp"}}}` in `.agents/mcp_config.json` |
| DeepSeek Harness | Add a Streamable HTTP server at that address in the MCP manager, with no headers |

The [skill](../skills/rharness/SKILL.md) teaches the workflow. Claude Code and clients that read `.agents/skills` find it when they start in this checkout.

## Tools

| Tool | Use |
| --- | --- |
| `describe_site` | Static site configuration: goal, zones, sensors with units, entry interlocks, and documents |
| `list_robots` | Robots with their ratings, cameras, and skill schemas |
| `get_world_state` | Current runtime state: poses, readings, entities, closed zones, and recent runs |
| `read_sensor`, `get_snapshot` | One sensor's recent history, or a camera image |
| `validate_plan` | Check a task graph without running it |
| `dispatch_plan`, `dispatch_skill` | Start work |
| `wait_for_event` | Wait until a result, alarm, interlock, or fault, then return what changed (tasks, closed zones, sensors in alarm, and changed entity values such as valve positions) |
| `get_task_result` | Measured data, checks, and photo from one task |
| `cancel` | Stop a task or a run |

None of these tools plan or expose the leak location; the simulator's ground truth is shown only in the operator console.

## Measure an agent

```sh
.venv/bin/python -m benchmarks.run --agent claude --seeds 100-104
```

`--agent` accepts `claude`, `codex`, or `agy` and invokes the CLI you are signed in to, making live model calls. Each incident gets a fresh server and an empty working directory, and the client may use only the harness tools. Results are written to `benchmark-results/latest`.

| Column | Meaning |
| --- | --- |
| `solved` | The leak is isolated and every other consumer has at least 3 bar |
| `isolated_at_s` | Simulated seconds from the agent's first call until the leak lost its supply |
| `released_m3` | Gas released |
| `exposure_s` | Seconds that a robot without the `ex` rating spent in gas |
| `outage_s` | Consumer-seconds without supply, excluding the leaking section |
| `tool_calls` | MCP calls |

The simulation runs in real time by default, so a slower agent releases more gas. Without `--agent`, the scripted policy in [benchmarks/policy.py](../benchmarks/policy.py) runs instead.
