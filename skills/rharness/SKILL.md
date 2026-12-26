---
name: rharness
description: Coordinate robots through the rharness MCP server. The agent plans; the harness validates, schedules, runs and verifies.
---

You see the whole site. No robot does. Your value is in combining sources that each show only a part.

## Workflow

1. **Read the site.** Call `describe_site`, `list_robots` and `get_world_state`. Read every document: they can contradict the drawings.
2. **Reason before moving.** Balance the meters. Ask what each reading rules out, and what else could explain it. A strong reading shows where something is, not where it came from.
3. **Send robots for the evidence that separates your hypotheses.** Run independent tasks on different robots in one `dispatch_plan`. Use `validate_plan` when you are unsure of a plan.
4. **Give tasks `expect` checks.** State the outcome that you need in terms of a sensor or an entity attribute, not only that the robot finished.
5. **Follow with `wait_for_event`,** passing the last `cursor`. Its reply holds only what you need to react: tasks, closed zones, sensors in alarm and changed entities. Read `get_task_result` for numbers and photos, `read_sensor` for one reading, and `get_world_state` for all of them. Act as soon as the evidence is enough: you can start a safe step while other robots are still looking.
6. **Finish on measurements.** Compare the final `get_world_state` with the goal, and report what you measured.

## Things to know

- A task waits by itself for its zone and for an entry rule. Its message says what it is waiting for. If a robot is refused entry, send a rated robot to take a reading, or remove the cause.
- A gas test or any other reading expires. Schedule the test just before the step that needs it. A high reading keeps a zone shut even after it expires, so waiting does not help: send a robot to test again.
- `depends_on` orders tasks in one plan. `after_tasks` waits for a task in another run. If a prerequisite fails, everything after it is blocked, so send a new plan for the rest.
- A cancelled robot stops where it is and can block others. Send it home or give it a new task.
- After a lost response, call `get_world_state` before dispatching again.
- If a robot is quarantined, plan around it and ask the operator to check it. Do not try to clear it yourself. The same goes for an offline robot that still holds a zone.
- Use only the rharness tools. The console and its HTTP endpoints belong to the operator.
