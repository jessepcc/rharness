# rharness

**Let an AI agent run a fleet of robots.** The agent sees every robot, sensor and document on a site and plans. The harness validates, schedules, runs and verifies.

![Four robots find and isolate a gas leak](docs/media/mission.gif)

*A recorded mission: Claude Code planning over MCP, in an incident chosen at random. The clip is sped up. It leaves out 80 seconds in which a parked scout blocked the operator and the agent had to replan. The agent that ran it also wrote the scenario, so treat it as a demonstration, not a benchmark.*

## Quick start

You need Python 3.12, Node.js 22, npm and Make. There is no API key, GPU, model server or ROS to set up.

```sh
make demo
```

Open the [operator console](http://127.0.0.1:8000), then connect the agent you already use:

```sh
claude mcp add --transport http --scope local rharness http://127.0.0.1:8000/mcp
```

Ask it: *"Use only the rharness tools. Find the gas leak, isolate it and bring every other consumer back into service."*

No agent at hand? `make bench` solves 32 incidents with a scripted planner.

On headless Linux, first run `sudo apt-get install python3-venv libegl1 libgl1-mesa-dri make`.

## Why this needs one planner that sees everything

Gas is leaking from one of six sections of a ring main. Every source on the site is incomplete, and some mislead:

| Source | What it tells you | What it cannot tell you |
| --- | --- | --- |
| Flow meters | Which half of the ring is losing gas | Which section |
| Fixed gas detectors | Where gas has drifted | Where it came from. One is also broken |
| Drone with a gas camera | The shape of the plume | Which pipe is under the cable tray |
| Two scout rovers | Gas along a pipe, and the position of each valve lever | Whether that gas belongs to the ring main |
| Paperwork | A permitted vent nearby, and a valve that was moved this morning | Where the leak is |

Only the fourth robot, a mobile manipulator, can turn a valve, and it is not rated for gas. The others must first make its path safe.

In the mission above, the strongest reading was in bay 5. The leak was in section L4: the wind had carried the gas next door.

The scripted planner tests this by naming the leaking section from different sets of evidence. Its rules were written while testing on the first 32 incidents, then run unchanged on 32 new ones:

| Evidence | First 32 | Unseen 32 |
| --- | --- | --- |
| Robots only | 20 | 18 |
| Fixed instruments and paperwork only | 13 | 11 |
| Everything together | 32 | 32 |

These are simple rules, written by the author of the scenario. They show that the evidence is split, not the best that a cleverer planner could do with part of it. The two partial figures have moved by up to 3 between runs, because the wind is turbulent and timing differs. Everything together has found all 32 every time.

The scripted planner solved all 64 incidents, isolating the leak after a median of 109 simulated seconds on the first 32 and 112 on the unseen 32. In one of the first 32, the unrated robot spent 0.1 s in gas before it withdrew. Rerun the first set with `make bench`, and the unseen set with `python -m benchmarks.run --seeds 100-131 --evidence`. The [results for each incident](docs/reference-trials.csv) are in the repository.

## How it works

| Layer | Does | Does not |
| --- | --- | --- |
| **Agent** (yours, outside this repository) | Reads the site, forms a hypothesis, sends a task graph, replans from results | Control motion |
| **Harness** (`rharness`) | Checks the whole plan, runs independent tasks in parallel, keeps robots out of each other's zones, refuses entry to unsafe areas, measures outcomes | Plan, or call a model |
| **Robots** (simulator, ROS 2 or your code) | Carry out one skill at a time, report progress and evidence, stop on request | Know the goal |

A task can state how to tell that it worked:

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

The harness measures each check itself. If the robot reports success but the pressure does not fall, the task fails, its dependents never start, and the agent is told what was measured.

Three rules hold whatever the agent asks for:

- **No evidence, no entry.** A robot without the right rating waits outside an area until a fresh reading shows that it is safe.
- **One robot per zone,** across simulators, ROS robots and your own drivers.
- **An unconfirmed stop locks the robot and its zones** until a person clears it. The agent has no tool for that.

## Use your own robots

| You have | Do this |
| --- | --- |
| A different simulated team | `make demo FLEET=scout=3,drone=2,operator=1` |
| A robot with a Python API | Copy [examples/custom_robot.py](examples/custom_robot.py), 80 lines, and run `make example` |
| An arm that runs MoveIt 2 | Name its positions in a [settings file](examples/panda_arm.json), then `python -m rharness --arm my_arm.json`. No code. See [robot arms](docs/moveit.md) |
| A low-cost arm that LeRobot can drive, such as an SO-101 | The same, with [these settings](examples/so101_arm.json). Experimental, and nothing avoids obstacles. See [LeRobot arms](docs/lerobot.md) |
| Other ROS 2 robots | Publish a manifest topic and an action server. The harness finds them. See [ROS 2](docs/ros.md) |
| Sensors that can send HTTP | List them in a [site file](examples/site.json) and `PUT` readings or JPEG frames |
| A mix | Repeat `--backend`, such as `python -m rharness --backend sim --backend ros` |

[Extension points](docs/extensions.md) has the details.

## Connect an agent

Any client that speaks MCP over Streamable HTTP works. [Setup and tips](docs/agents.md) cover Claude Code, Codex, Antigravity and DeepSeek Harness. All of them get the same 11 tools and can load the same [skill](skills/rharness/SKILL.md).

Three agents each ran the same three incidents once, on 24 December 2026. The incidents were chosen before the first run, and all nine sessions met the goal. These are medians, next to the scripted planner on the same incidents.

**All of these runs used the old entry rule**, at commit [`3991a42`](https://github.com/jessepcc/rharness/tree/3991a42). The agents have not been run again since the rule changed:

| Planner | Leak stopped after | Gas released | Healthy consumers without supply | Unrated robot in gas |
| --- | --- | --- | --- | --- |
| Codex, `gpt-6.2-sol` | 58 s | 3.2 m³ | 248 s | Never |
| Scripted planner | 109 s | 5.8 m³ | 158 s | Never |
| Antigravity, `gemini-4-neon-medium` | 115 s | 6.2 m³ | 201 s | Never |
| Claude Code, `claude-sonnet-5-5` | 277 s | 10.6 m³ | 163 s | 2 of 3 incidents, 2.0 s in total |

Supply loss is added up across consumers. The agents' clock ran in real time while they were thinking. One session per incident shows that agents can do this task, not which agent is best. The [session data](docs/live-agent-trials.csv) has a row for each run, including the planner's.

In the Claude Code sessions, the valve robot's own gas monitor made it withdraw four times. Before one of those entries, a scout had measured 27% LEL in the bay. Under the old rule that reading expired after 120 s, and a low reading from the fixed detector then opened the bay. Now a high reading keeps the bay shut until a scout tests it again. That does not rule out every withdrawal: gas can still drift into a bay after it tests clean.

To measure your own agent, run `python -m benchmarks.run --agent claude --seeds 100-102`. This makes live model calls on your account.

## Limits

- The robots, valves and contacts are simulated with MuJoCo physics. Robot poses are exact, and the gas plume and pipe flow are simplified models. A result here says nothing about real gas or real hardware.
- The server listens on loopback and has no login. Any local process can use the operator's controls, including an agent with shell access. See [SECURITY.md](SECURITY.md).
- State is in memory. Restarting the server forgets it.
- Entry rules protect a zone's boundary. A robot already inside must protect itself.

## Develop

`make check` runs the console tests, linters and Python tests. `make packaging-check` installs the built wheel elsewhere and starts it. [CONTRIBUTING.md](CONTRIBUTING.md) says where things live.

An earlier demo compared how three agents planned a two-arm relay. The demo is gone; [its results](docs/agent-comparison.md) remain.

[Apache-2.0](LICENSE)
