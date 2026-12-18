# rharness

Give two virtual robot arms one goal. **Move the orange parcel to the opposite dock.** Neither arm can reach both docks. They must exchange the same parcel at a shared station.

The default demo runs in MuJoCo with a live camera, a React console and an MCP server. It needs no API key, model server or ROS installation. The operator chooses a destination. Robot assignments, the handoff location and the number of transfers come from the current scene and the available skills.

![A live parcel handoff with the agent's MCP calls alongside the MuJoCo camera](docs/handoff.png)

## Run the demo

From a checkout, use Python 3.12, Node.js 22 or newer, npm and Make. Headless Linux also needs EGL and a graphics driver. On Ubuntu 24.04 you can install the system dependencies with `sudo apt-get install python3-venv libegl1 libgl1-mesa-dri make`.

```sh
make demo
```

Open [the console](http://127.0.0.1:8000) and select **Start delivery**. The first launch creates a Python environment and builds the web app. Use `make demo PYTHON=python3.12` if necessary. On Linux without a GPU, try `LIBGL_ALWAYS_SOFTWARE=1 make demo`.

### Apple Silicon

Use a native terminal and the Xcode Command Line Tools for Make. If needed, install the tools with `xcode-select --install` and the runtimes with `brew install python@3.12 node`. Confirm all three architecture checks print `arm64`.

```sh
uname -m
python3.12 -c 'import platform; print(platform.machine())'
node -p process.arch
unset MUJOCO_GL
make check PYTHON=python3.12
make demo
```

With a native Python 3.12 managed by uv, use `make check PYTHON="$(uv python find 3.12)"` instead. The first setup creates `.venv` and installs MuJoCo there. Make reuses this environment, so use a fresh checkout if your existing environment was created under Rosetta.

Open [the dashboard](http://127.0.0.1:8000). The camera uses offscreen Apple CGL on the scene worker. Ordinary Python works here. MuJoCo's [passive window viewer](https://mujoco.readthedocs.io/en/stable/python.html#passive-viewer) has separate main-thread requirements. Avoid Linux EGL settings and GLFW in the macOS process. If another program preloads MuJoCo, set `MUJOCO_GL=cgl` before the first import. On a Mac without an accelerated CGL pixel format, such as a virtual CI runner, the harness reports the fallback and uses Apple’s software renderer. It runs the same MuJoCo camera at a lower frame rate.

Press Control-C to stop the server, even with the camera open. Run `make demo` again for a new scene.

### See the robots change their plan

1. Note the starting dock. Watch the first arm place the parcel on the chosen pad and move clear. The other arm can pick up only after the handoff is verified.
2. Select the starting dock as the new destination. Block the pad used on the first trip. The preview should show a different pad and reversed roles. Start the return delivery without resetting the scene.
3. Block every shared pad while the parcel is docked. The console reports that there is no route and the server rejects dispatch. Unblock a pad to restore a route. Select that pad as the destination to get a single transfer.
4. **Shuffle scene** changes station positions and samples a pair of endpoints requiring cooperation. To reproduce a layout, run `make demo SEED=7` with the seed shown in the console. Add `SPEED=3` for faster playback.

The [workcell model](rharness/assets/relay.json) specifies mechanical geometry and station bounds. Each arm computes its reach through inverse kinematics. A [weighted graph](rharness/delivery.py) connects station pairs allowed by each live skill schema. A shortest path minimizes the sum of straight-line transfer distances. The [scheduler](rharness/fleet.py) enforces dependencies and locks. The [controller](rharness/relay_scene.py) drives joint servos and checks the released parcel against the simulated contacts, pose and velocity. See [simulation details and limits](docs/simulation.md).

## Connect an agent

[Set up Codex, Claude Code or Antigravity](docs/agents.md) on the machine running the demo. All three can use the same Streamable HTTP server at `http://127.0.0.1:8000/mcp`. The [fleet skill](skills/rharness/SKILL.md) is also linked from the project skill directories.

> Use rharness to deliver the orange parcel to the other dock. Verify placement and report the handoff and run ID.

- **Goal dispatch** — `make demo MCP_CONTROL=goal` lets an agent specify a destination. The server chooses the route.
- **Agent planning** — `make demo MCP_CONTROL=plan` hides the route from MCP and asks the client to supply its own dependent tasks. The operator still sees the workcell and route preview.
- **Compare agents** — [Run matched trials](docs/agents.md#run-a-matched-comparison) on isolated simulators and export distances, timings and observed results. This is optional and uses your model accounts.

The default mode offers both dispatch paths, single skills, discovery, snapshots, cancellation and event-driven verification. The activity panel shows observed tool calls. The displayed agent name is an operator-supplied label.

## Evaluate manipulation with RoboDojo

[Run an agent and policy comparison](docs/robodojo.md) with the official dual ARX X5 simulator. A vision-capable agent submits a plan through MCP, rharness schedules the arm skills and RoboDojo grades the physical outcome. This optional benchmark requires a separate NVIDIA Isaac Sim environment. The [36-episode pilot](docs/robodojo-pilot.md) compares Codex, Claude Code and Antigravity on button pressing and stacking.

The [max-effort follow-up](docs/robodojo-max.md) compares GPT-6.3 Astra and Claude Opus 5.5 on the same layouts. It separates the 24 live trials under the original 83-second deadline from a longer replay experiment.

In the [closed-loop Towers experiment](docs/robodojo-feedback.md), each agent can inspect new camera views, change its next move and retry a missed grasp. [Run with `--closed-loop`](docs/robodojo.md#run-towers-with-closed-loop-planning) to remove the planning deadline and keep the original motion budget.

## Coordinate different robots

In the [interactive apartment](docs/interactive.md), a SCARA arm finds a cyan block from camera pixels, places it in a bin and parks. Only then can a mobile vacuum enter the shared desk zone. A Python program or an external MCP client can make the decisions. Both use the same validated operations. The server runs locally without a model.

```sh
make setup
.venv/bin/python -m benchmarks.interactive --out benchmark-results/desk-example
```

Choose a new output directory for each run. The four isolated MuJoCo trials save the images and action receipts, including a recovery after the block moves between exposure and pickup. See the [measured results and proof limits](docs/interactive.md#what-ran) and [independent camera and Wi-Fi inputs](docs/sensors.md).

## Profiles

| Command | Workcell | Execution |
| --- | --- | --- |
| `make demo` | Parcel relay | Local MuJoCo dynamics, shared camera and live route search |
| `make apartment` | Arm and vacuum | Optional [apartment regression example](rharness/assets/apartment_plan.json) with parallel tasks, leader controls, recording and fault injection |
| `rharness --backend interactive --port 8100` | Arm and vacuum | MCP and sensor ingestion only, bounded absolute motion and measured feedback |
| [ROS 2 Jazzy setup](docs/ros.md) | Arm and vacuum | Separate processes with namespaced actions, latched manifests, camera and joint topics, TF and clock |

All profiles share the [contracts](rharness/contracts.py) and [fleet scheduler](rharness/fleet.py). For the console profiles, the [operator API](http://127.0.0.1:8000/docs) sends JSON telemetry over `/ws` and separate MJPEG streams over `/api/cameras/{robot}/{camera}/stream`. See [extension points](docs/extensions.md) for policies, the [ROS action](ros2/src/rharness_interfaces/action/ExecuteSkill.action) and other transports.

Use one server on a trusted workstation. The CLI binds to loopback without authentication. Runs, snapshots and event history live in memory. The scheduler retains up to 24 missions and 150 events. Its zone locks apply within one harness process. Keep the ROS demo on an isolated local domain.

This is a virtual demo. The relay uses known simulator poses and idealized suction. The ROS bridge currently serves the apartment profile. Physical drivers, collision safety for hardware, trained policies, Open-RMF, Gazebo and Isaac Sim are outside this demo.

## Verify

```sh
make check
```

This builds the console, runs React component tests, checks Python formatting and lint, and runs pytest with coverage, including the [desk interlock and Z3 proofs](docs/interactive.md#machine-checked-properties). Tests exercise real MuJoCo motion, contacts and camera rendering, a renamed workcell, route changes, a three-carrier graph, failed pickup and interrupted motion. Rendering tests check that the same seed restores the camera image after a shuffle. Loopback tests exercise HTTP, WebSocket, MJPEG, event-driven MCP completion and restarting with live clients attached. The [CI workflow](.github/workflows/verify.yml) runs the simulator on Apple Silicon and Linux. The middleware tests skip locally unless the [ROS overlay](docs/ros.md) is present.

## Packaging and contribution

Run `make wheel` for an installable wheel including the built dashboard and simulation assets. Run `make packaging-check` to install it in a clean environment and launch it outside the checkout. To run from a local wheel in a fresh Python 3.12 environment, use the appropriate filename from `dist/`.

```sh
python -m pip install 'dist/rharness-0.1.0-py3-none-any.whl[sim]'
rharness --seed 7
```

A direct Python-only build from source requires a separate dashboard build. For development, `make demo` builds both. See [contribution and testing guidance](CONTRIBUTING.md).

## License

The project is available under [Apache-2.0](LICENSE). The bundled web libraries and fonts keep their own licenses. The console build includes their texts in `THIRD-PARTY-NOTICES.txt`.
