# Driving the relay with an agent

Start the [demo](../README.md#run-the-demo) on the Mac or Linux computer where the client runs. The dashboard and clients share one simulator on that computer. The MCP endpoint uses Streamable HTTP on `http://127.0.0.1:8000/mcp`. It has no credentials. Keep it on loopback. A remote runner's loopback points back to that runner.

## Connect one local client

From the repository root, use the setup for your client. The server must be running for a connection check. Sign in to the client using its normal login. A local simulation requires no inference account. A model-driven session uses your client subscription or API allowance.

### Codex

```sh
codex mcp add rharness --url http://127.0.0.1:8000/mcp
codex mcp get rharness
codex
```

This adds a user configuration. Start a new local CLI or desktop session in this checkout. Remove it with `codex mcp remove rharness`. See [Codex MCP](https://developers.openai.com/codex/mcp/).

### Claude Code

```sh
claude mcp add --transport http --scope local rharness http://127.0.0.1:8000/mcp
claude mcp get rharness
claude
```

This registration is private to your local checkout. Use `/mcp` to inspect status. Remove it with `claude mcp remove --scope local rharness`. See [Claude Code MCP](https://code.claude.com/docs/en/mcp).

### Antigravity

Add the following server in `.agents/mcp_config.json` in the checkout. Merge the entry into any existing `mcpServers` map. The file is ignored by Git. Open the checkout in Antigravity or run `agy` here. Use `/mcp` in the session to inspect workspace servers. The standalone `agy mcp list` may only show global entries.

```json
{
  "mcpServers": {
    "rharness": { "serverUrl": "http://127.0.0.1:8000/mcp" }
  }
}
```

To use a global entry instead, run `agy mcp add --type http rharness http://127.0.0.1:8000/mcp`. Remove only the entry you added. See [Antigravity MCP](https://antigravity.google/docs/mcp/).

### DeepSeek Harness

In Settings, add a server named `rharness` through the [MCP manager](https://github.com/deepseek-ai/deepseek-harness/blob/master/packages/mcp/mcp-manager/README.md). Choose Streamable HTTP, enter `http://127.0.0.1:8000/mcp`, and leave headers empty for this local simulator. Probe the entry and enable it. The [MCP client](https://github.com/deepseek-ai/deepseek-harness/blob/master/docs/subsystems/mcp.md) discovers the robot tools directly. Desktop screen and mouse access are unnecessary. This setup follows the upstream documentation and has not been tested with the local app.

For [RoboDojo](robodojo.md), use the benchmark launcher. It creates a new, short-lived MCP endpoint for each agent decision. The pilot includes CLI adapters for Codex, Claude Code and Antigravity. Adding a different harness requires a client adapter, a model that can process the RGB views, and a new experimental label.

### Check the connection

> Use only the rharness MCP tools. List the online robots, read the current world state, and tell me the seed and where the parcel is. Leave it there.

Compare the response to the dashboard. The activity panel displays recent observed calls. The runtime name comes from the operator's `--agent` label. It does not authenticate the client. Use one dispatcher at a time.

## Choose who plans

The default `make demo` advertises all eight relay tools. Restart with one of these options to compare dispatch interfaces. Reconnect the client after a mode change so it can rediscover the tools.

| Start command | MCP dispatch available | Route preview in MCP |
| --- | --- | --- |
| `make demo MCP_CONTROL=goal` | `deliver_parcel(destination)` | Yes |
| `make demo MCP_CONTROL=plan` | `dispatch_plan(plan)` | Hidden |
| `make demo` | Both plus `dispatch_skill` | Yes |

In **goal mode**, ask the client to submit the other dock's ID. The fleet resolves the carriers, pad and dependency chain from the current graph.

> Use rharness to deliver the parcel to the opposite dock with deliver_parcel. Wait for completion. Report the run ID, handoff and final location.

In **plan mode**, ask the client to choose an open pad and construct the chain. Both world queries and event responses omit the route. The dashboard remains available to the operator. These modes control the MCP interface only. For a comparison that removes the dashboard and REST API entirely, use the runner below.

> Use only rharness MCP. Deliver the parcel to the opposite dock with dispatch_plan. Minimize total straight-line carry distance. Verify the final placement and report the run ID and handoff.

Use the [fleet skill](../skills/rharness/SKILL.md) for longer workflows. A parcel plan has a goal and a list of tasks. Each task supplies an ID, robot, skill and params. Each next task must explicitly depend on its predecessor and use the previous target as its source. The relay validates the entire chain before motion and rejects a competing mission while the parcel is in use. Rejection leaves the current run intact.

After dispatch, keep the run ID and pass the returned cursor to `wait_for_event(after=...)`. Advance the cursor after every wake. Check the matching run. A wake can mean the first arm placed the parcel or an unrelated change happened. On success, the parcel must be released at the requested station. `get_snapshot` can provide visual evidence to an image-capable model. To stop, call `cancel_skill` with the run ID and check the terminal status. A stopped arm away from park requires a scene shuffle to recover.

## Run a matched comparison

See the [Apple Silicon experiment](agent-comparison.md) for measured times, handoff choices and a per-run CSV from 72 matched sessions and 12 follow-up sessions.

The [benchmark runner](../benchmarks/run.py) starts an isolated MuJoCo fleet and an MCP-only endpoint on a fresh loopback port for each session. It passes the client a temporary server named `relaylab`. It never calls dispatch on the agent's behalf. Your dashboard and existing project settings are separate. The clients run with their own accounts and may retain provider-side history. Review your account usage before a large batch.

Run `make setup` first. For one real model call sequence, use the following command. Each run requires a fresh output location for that case to avoid overwriting evidence.

```sh
.venv/bin/python -m benchmarks.run codex --layouts 1 --mode plan --level brief --out benchmark-results/smoke
```

For a full comparison, launch these three commands in separate terminals. Each executes 24 sequential sessions. The seed, case order and three prompt variants are identical across clients. Use `--model` if your account has different model access and record that change.

```sh
.venv/bin/python -m benchmarks.run codex  --layouts 4 --out benchmark-results/main
.venv/bin/python -m benchmarks.run claude --layouts 4 --out benchmark-results/main
.venv/bin/python -m benchmarks.run agy    --layouts 4 --out benchmark-results/main
.venv/bin/python -m benchmarks.report benchmark-results/main > benchmark-results/main.csv
```

An optional fourth prompt, `--mode plan --level cost`, appends only “Minimize total straight-line carry distance.” to the brief. Use a separate output root for this follow-up.

- **Layouts** — Python's `Random(20261215)` samples distinct seeds. In each group of four, the third and fourth have the preferred handoff pad blocked before the agent connects. The default simulation rate is 3×. Use `--speed 1` for normal playback.
- **Timing** — The elapsed clock starts just before launching the agent and ends after CLI exit. It includes startup, network, tool calls, motion, checking and reporting. Dispatch time ends at mission acceptance. Motion time runs from acceptance to the last terminal task event. None of these measures pure model inference.
- **Evidence** — Each case saves a JSON record of the exact prompt, model requested, initial reference geometry and route, accepted tasks, observed parcel transitions, events, final answer and available usage counts. The reference route is recorded by the observer even when hidden from the agent. JPEGs come from the actual task finishes. Inspect reports before sharing. CLI token and cache definitions differ.
- **Scoring** — The CSV separates physical success, a terminal MCP world returned to the client, and presence of the correct run ID in the answer. The route metric enumerates feasible shared pads from observed reach and sums station-center distances in meters. It applies to the supplied two-arm cell. It excludes lift distance, joint motion, time and energy.
