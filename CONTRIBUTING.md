# Contributing to rharness

Use a local checkout, Python 3.12, Node.js 22 and the [platform setup](README.md#run-the-demo). Run `make check` before submitting a change. Run `make packaging-check` when changing dependencies, entry points, console assets or distribution. The latter installs the built wheel and launches the console outside the checkout.

## Where to change behavior

- **Planning** — Put station search in `delivery.py` and mission admission in `fleet.py`. The scheduler understands skills, dependencies and resources. Workcell-specific constraints belong to the backend.
- **Motion** — Implement a [policy or transport](docs/extensions.md) against the existing contracts. Keep blocking simulator work on the scene thread. Prove completion from observations.
- **Operator tools** — Keep the web and MCP interfaces on the same fleet. Validate inputs before admission and treat incoming messages as data.
- **Experiments** — Use [isolated trials](docs/agents.md#run-a-matched-comparison) for model calls. The default test suite must run without model accounts, ROS or physical equipment.

Include a regression test for a bug. For routing changes, exercise a renamed or rearranged cell and a failed route. For UI changes, check the live console with the camera attached, then disconnect and reconnect. A pull request should identify the behavior, the checks actually run and any skipped platform or dependency.

Keep credentials, client configuration, raw sessions and personal data out of commits. For reports, include a seed, platform, package versions and sanitized events sufficient to reproduce the issue. A simulated result does not establish safety for physical hardware.
