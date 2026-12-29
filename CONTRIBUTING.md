# Contributing to rharness

Set up with the [quick start](README.md#quick-start), and run `make check` before opening a pull request. Also run `make packaging-check` if you change dependencies, entry points, or console assets.

## Where things live

| Change | Place |
| --- | --- |
| Validation, scheduling, entry rules, and verification | `rharness/fleet.py`, with data types in `contracts.py` and `site.py` |
| Agent-facing MCP tools | `rharness/mcp_server.py` |
| Operator HTTP API and console | `rharness/api.py` and `web/` |
| Simulated plant, robots, and incidents | `rharness/sim/` |
| ROS 2 bridge and demo nodes | `rharness/ros.py` and `ros2/` |
| MoveIt 2 and LeRobot arm connectors | `rharness/moveit.py` and `rharness/lerobot.py` (shared logic in `rharness/stations.py`) |
| Scripted planner and agent trials | `benchmarks/` |

Keep planning outside `rharness/`: nothing in the package should choose a goal, pick a route between robots, or select the next task. Outcomes must be measured from sensors or entity state rather than trusting a robot's self-reported status.

## Pull requests

- Add a test that fails without your fix.
- If you change robot motion or waiting behavior, run `python -m benchmarks.run --seeds 0-7`.
- If you change the console, check it in a browser with a mission running.
- Keep unit tests passing without a model account, ROS, or hardware.
- State what you ran and what you could not run. The Verify workflow does not run on pushes or pull requests; a maintainer starts it by hand.

Do not commit credentials, client settings, or raw agent transcripts. Simulated test results do not establish safety on physical equipment.
