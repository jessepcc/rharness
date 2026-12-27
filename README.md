# rharness

**Run a fleet of robots from an AI agent.** The agent inspects every robot, sensor, and site document and produces a task graph. The harness validates the graph, schedules parallel tasks, enforces zone and safety interlocks, and verifies outcomes independently.

![Four robots find and isolate a gas leak](docs/media/mission.gif)

*A recorded mission: Claude Code planning over MCP, in an incident chosen at random. The clip is sped up and omits 80 seconds in which a parked scout blocked the operator and the agent had to replan. Because the agent that ran it also wrote the scenario, treat this as a demonstration rather than a benchmark.*

## Quick start

Requirements: Python 3.12, Node.js 22, npm, and Make. No API key, GPU, model server, or ROS installation is required.

```sh
make demo
```

Open the [operator console](http://127.0.0.1:8000), then connect the agent you already use:

```sh
claude mcp add --transport http --scope local rharness http://127.0.0.1:8000/mcp
```

Ask it: *"Use only the rharness tools. Find the gas leak, isolate it and bring every other consumer back into service."*

Without an agent, run `make bench` to solve 32 incidents with the scripted planner.

On headless Linux, first run `sudo apt-get install python3-venv libegl1 libgl1-mesa-dri make`.

## Why this needs one planner that sees everything

Gas is leaking from one of six sections of a ring main. Every source on the site is incomplete, and some mislead:

| Source | What it tells you | What it cannot tell you |
| --- | --- | --- |
| Flow meters | Which half of the ring is losing gas | Which section |
| Fixed gas detectors | Where gas has drifted | Where it came from (and one detector is broken) |
| Drone with a gas camera | The shape of the plume | Which pipe is under the cable tray |
| Two scout rovers | Gas along a pipe, and the position of each valve lever | Whether that gas belongs to the ring main |
| Paperwork | A permitted vent nearby, and a valve moved this morning | Where the leak is |

Only the fourth robot, a mobile manipulator, can turn a valve, and it is not rated for gas. The others must clear its path first.

In the mission above, the strongest reading was in bay 5, but the leak was in section L4 because the wind had carried the gas next door.

The scripted planner compares how accurately different evidence subsets identify the leaking section. Its rules were written while testing on the first 32 incidents and then run unchanged on 32 unseen ones:

| Evidence | First 32 | Unseen 32 |
| --- | --- | --- |
| Robots only | 20 | 18 |
| Fixed instruments and paperwork only | 13 | 11 |
| Everything together | 32 | 32 |

These are simple heuristic rules written by the scenario author to show that evidence is split across sources; a stronger planner might infer more from partial evidence. The two partial scores have varied by up to 3 across runs due to turbulent wind and timing differences, while combining everything has found all 32 every time.

The scripted planner solved all 64 incidents, isolating the leak after a median of 109 simulated seconds on the first 32 and 112 on the unseen 32. In one of the first 32, the unrated robot spent 0.1 s in gas before withdrawing. Rerun the first set with `make bench`, and the unseen set with `python -m benchmarks.run --seeds 100-131 --evidence`. Per-incident data is in [docs/reference-trials.csv](docs/reference-trials.csv).

## How it works

| Layer | Does | Does not |
| --- | --- | --- |
| **Agent** (external to this repository) | Reads the site, forms a hypothesis, submits a task graph, and replans from measured results | Control motion |
| **Harness** (`rharness`) | Validates the whole plan, runs independent tasks in parallel, enforces exclusive zones, blocks entry to unsafe areas, and measures outcomes | Plan or call a model |
| **Robots** (simulator, ROS 2, or your code) | Executes one skill at a time, reports progress and evidence, and stops on request | Know the mission goal |

A task can state how to verify that it worked:

```json
{
  "id": "cut_supply",
  "robot": "operator_1",
  "skill": "operate_valve",
  "params": { "valve": "V6", "position": "closed", "bay": "bay_6" },
  "depends_on": ["test_gas"],
  "expect": [
    { "entity": "V6", "attribute": "position", "op": "==", "value": "closed" },
    { "sensor": "pressure_4", "op": "<", "value": 1, "within_s": 90 },
    { "sensor": "pressure_6", "op": ">=", "value": 3 }
  ]
}
```

The harness measures each check itself. If the robot reports success but the pressure does not fall, the task fails, its dependents never start, and the agent receives what was actually measured.

Three invariants apply regardless of what the agent requests:

- **Entry interlocks require fresh readings.** A robot without the exempt rating waits outside an area until fresh evidence confirms it is safe.
- **Exclusive zone locking.** At most one robot occupies a zone at a time across simulators, ROS robots, and custom drivers.
- **Operator-only quarantine clearance.** An unconfirmed stop locks the robot and its zones until a human clears it; no MCP tool can override quarantine.

## Use your own robots

| You have | Setup |
| --- | --- |
| A different simulated team | `make demo FLEET=scout=3,drone=2,operator=1` |
| A robot with a Python API | Copy [examples/custom_robot.py](examples/custom_robot.py) (80 lines) and run `make example` |
| An arm that runs MoveIt 2 | Define named stations in a [settings file](examples/panda_arm.json) and run `python -m rharness --arm my_arm.json` without writing a driver; see [robot arms](docs/moveit.md) |
| A low-cost arm driven by LeRobot (such as SO-101) | Configure stations in a [settings file](examples/so101_arm.json) (experimental; no obstacle avoidance); see [LeRobot arms](docs/lerobot.md) |
| Other ROS 2 robots | Publish a manifest topic and an action server for automatic discovery; see [ROS 2](docs/ros.md) |
| Sensors that can send HTTP | List them in a [site file](examples/site.json) and `PUT` readings or JPEG frames |
| A mixed fleet | Repeat `--backend`, such as `python -m rharness --backend sim --backend ros` |

See [extension points](docs/extensions.md) for details.

## Connect an agent

Any client supporting MCP over Streamable HTTP works. [docs/agents.md](docs/agents.md) covers Claude Code, Codex, Antigravity, and DeepSeek Harness. All of them expose the same 11 tools and can load the same [skill](skills/rharness/SKILL.md).

Three agents each ran the same three incidents once on 24 December 2026. The incidents were chosen before the first run, and all nine sessions met the goal. The table shows medians alongside the scripted planner on the same incidents.

**All of these runs used the old entry rule**, at commit [`3991a42`](https://github.com/jessepcc/rharness/tree/3991a42). The agents have not been re-run since the rule changed:

| Planner | Leak stopped after | Gas released | Healthy consumers without supply | Unrated robot in gas |
| --- | --- | --- | --- | --- |
| Codex, `gpt-6.2-sol` | 58 s | 3.2 m³ | 248 s | Never |
| Scripted planner | 109 s | 5.8 m³ | 158 s | Never |
| Antigravity, `gemini-4-neon-medium` | 115 s | 6.2 m³ | 201 s | Never |
| Claude Code, `claude-sonnet-5-5` | 277 s | 10.6 m³ | 163 s | 2 of 3 incidents, 2.0 s in total |

Supply loss is summed across healthy consumers. Agent clocks ran in real time while thinking. One session per incident shows that agents can complete the task, not which agent ranks best. Per-run data, including the scripted planner, is in [docs/live-agent-trials.csv](docs/live-agent-trials.csv).

In the Claude Code sessions, the valve robot's onboard gas monitor triggered four withdrawals. Before one of those entries, a scout had measured 27% LEL in the bay. Under the old rule, that reading expired after 120 s and a low fixed-detector reading then reopened the bay. Now a high reading keeps the bay shut until the same sensor reads clearly below the limit again (though gas can still drift into a bay after a clean test).

To test your own agent, run `python -m benchmarks.run --agent claude --seeds 100-102`. This makes live model calls on your account.

## Limits

- Robots, valves, and contacts are simulated in MuJoCo. Robot poses are exact, and the gas plume and pipe flow are simplified models; results here do not apply to real gas or physical hardware.
- The server binds to loopback (`127.0.0.1`) with no authentication. Any local process, including an agent with shell access, can call operator endpoints. See [SECURITY.md](SECURITY.md).
- State is kept in memory and lost on server restart.
- Entry interlocks guard the zone boundary; a robot already inside a zone must protect itself.

## Develop

Run `make check` for console tests, linters, and Python tests. Run `make packaging-check` to build the wheel, install it in a clean environment, and smoke-test the server. See [CONTRIBUTING.md](CONTRIBUTING.md) for the repository layout.

Results from an earlier two-arm parcel relay demo are kept in [docs/agent-comparison.md](docs/agent-comparison.md) for reference.

[Apache-2.0](LICENSE)
