# Connecting an agent

Start the server locally:

```sh
make demo
```

MCP endpoint (Streamable HTTP, loopback only, no auth): `http://127.0.0.1:8000/mcp`.

## Client setup

### Codex

```sh
codex mcp add rharness --url http://127.0.0.1:8000/mcp
codex
```

### Claude Code

```sh
claude mcp add --transport http --scope local rharness http://127.0.0.1:8000/mcp
claude
```

### Antigravity

Add to `.agents/mcp_config.json` in the checkout:

```json
{
  "mcpServers": {
    "rharness": { "serverUrl": "http://127.0.0.1:8000/mcp" }
  }
}
```

### DeepSeek Harness

Add a Streamable HTTP server named `rharness` at `http://127.0.0.1:8000/mcp` with no headers in the MCP manager.

## Agent-only planning

There is no server-side route planner or `deliver_parcel` tool. Every backend exposes the same MCP surface:

- `list_robots`, `get_world_state`, `get_snapshot`, `read_sensor` (when configured)
- `validate_plan` (dry-run, zero side effects)
- `dispatch_plan`, `dispatch_skill` (optional `expected_revision` and `wait=true`)
- `wait_for_event`, `cancel_skill`

Example prompt:

> Use only rharness MCP. Deliver the parcel to the opposite dock. Validate your plan with `validate_plan` before calling `dispatch_plan`. Minimize total straight-line carry distance. Wait for completion and report the run ID, handoff and final location.

## Benchmarks

- **Parcel relay (plan-only):** `.venv/bin/python -m benchmarks.run codex --layouts 1 --level brief --out benchmark-results/relay-smoke`
- **Apartment (mixed robot):** `.venv/bin/python -m benchmarks.apartment codex --out benchmark-results/apt-smoke` (add `--fault` for mid-run failure recovery; [results](apartment-trials.md))
- **Export relay CSV:** `.venv/bin/python -m benchmarks.report benchmark-results/main > benchmark-results/main.csv`

Archived historical relay comparison results live in [agent-comparison.md](agent-comparison.md) and `docs/agent-trials.csv`.
