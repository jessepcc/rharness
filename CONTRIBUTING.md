# Contributing to rharness

Set up with the [quick start](README.md#quick-start), and run `make check` before you open a pull request. Also run `make packaging-check` if you changed dependencies, entry points or the console's assets.

## Where things live

| Change | Place |
| --- | --- |
| Checking, scheduling, entry rules, verification | `rharness/fleet.py`, with its data types in `contracts.py` and `site.py` |
| What agents can call | `rharness/mcp_server.py` |
| What operators can call | `rharness/api.py`, and `web/` for the console |
| Simulated plant, robots and incidents | `rharness/sim/` |
| ROS 2 | `rharness/ros.py` and `ros2/` |
| Arms that run MoveIt 2 or LeRobot | `rharness/moveit.py` and `rharness/lerobot.py`. What they share is in `rharness/stations.py` |
| Scripted planner and agent trials | `benchmarks/` |

Two rules shape the design. The agent plans, so nothing in `rharness/` may choose a goal, a route between robots or a next step. And an outcome is measured, so a robot's own report never counts as proof.

## Pull requests

- Add a test that fails without your fix.
- If you change how robots move or wait, run several incidents with `python -m benchmarks.run --seeds 0-7`.
- If you change the console, look at it with a mission running.
- Tests must pass without a model account, ROS or hardware.
- Say what you ran, and what you could not run.

Keep credentials, client settings and raw agent sessions out of commits. A simulated result does not show that something is safe on real equipment.
