---
name: rharness
description: Coordinate robots through the rharness MCP server. The agent plans; the harness validates, schedules, runs and verifies.
---

Only you have access to every robot, sensor, and site document. Combine them before dispatching work.

## Workflow

1. **Read the site.** Call `describe_site`, `list_robots`, and `get_world_state`. Read every document, because logs and permits can contradict the drawings.
2. **Reason before moving.** Balance the meters, check what each reading rules out, and consider alternative explanations. A high reading shows where gas is present, not where it originated.
3. **Send robots to separate hypotheses.** Run independent tasks on different robots in one `dispatch_plan`. Call `validate_plan` when you are unsure of a plan.
4. **Give tasks `expect` checks.** State the required outcome in terms of a sensor or entity attribute rather than relying on the robot's completion status alone.
5. **Follow with `wait_for_event`,** passing the latest `cursor`. Its reply contains only what changed or needs attention: tasks, closed zones, sensors in alarm, and changed entities. Call `get_task_result` for measurements and photos, `read_sensor` for one sensor's history, and `get_world_state` for the full snapshot. Act as soon as the evidence supports a safe step, even while other robots are still running.
6. **Finish on measurements.** Compare the final `get_world_state` with the site goal and report what was measured.

## Things to know

- A task waits automatically for its zone and entry interlocks, and its message explains what is holding it. If a robot is refused entry, send a rated robot to take a reading or remove the cause.
- Sensor readings expire. Schedule a gas test right before the step that depends on it. A high reading keeps a zone shut even after it expires, so waiting does not clear it: send a robot to retest.
- `depends_on` orders tasks within one plan; `after_tasks` waits for a task in another run. If a prerequisite fails, its dependents are blocked, so submit a new plan for the remaining work.
- A cancelled robot stops in place and can block others. Send it home or assign a new task.
- After a lost response, call `get_world_state` before dispatching again.
- If a robot is quarantined, plan around it and ask the operator to inspect it. Do not attempt to clear quarantine or release an offline robot's zones yourself.
- Use only the rharness MCP tools. Operator HTTP endpoints and the console belong to the human operator.
