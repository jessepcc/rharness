# rharness

Give two virtual robot arms one goal. **Move the orange parcel to the opposite dock.** Neither arm can reach both docks. They must exchange the same parcel at a shared station.

The default demo runs in MuJoCo with a live camera, a React console and an MCP server. It needs no API key, model server or ROS installation. The operator chooses a destination. Robot assignments, the handoff location and the number of transfers come from the current scene and the available skills.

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

Start the harness first. Its Streamable HTTP MCP endpoint is [http://127.0.0.1:8000/mcp](http://127.0.0.1:8000/mcp). From the repository root, use either client.

```sh
codex mcp add rharness --url http://127.0.0.1:8000/mcp

claude mcp add --transport http rharness http://127.0.0.1:8000/mcp
```

The project links both clients' skill folders to [the fleet skill](skills/rharness/SKILL.md). Start a new client session in this checkout. If symlinks are unavailable, point the agent directly at that file. Try this prompt.

> Deliver the orange parcel to the other dock. Inspect the camera, choose a route from current capabilities, and tell me where the handoff happened. Verify the final placement.

The agent interprets natural language. It can call `list_robots`, `get_world_state` and `get_snapshot`, then submit just the observed destination ID to `deliver_parcel`. The server computes the route at dispatch. `wait_for_event` wakes on terminal results, scene changes and faults. Check the returned run ID through completion. A single wake may only indicate an intermediate placement.

For other workflows use `dispatch_skill`, `dispatch_plan` or `cancel_skill`. The dashboard shows advertised tools, online namespaces and observed tool calls. Use `.venv/bin/python -m rharness --agent "my agent / model"` to label a connected runtime. The server has no access to a client's private reasoning.

## Profiles

| Command | Workcell | Execution |
| --- | --- | --- |
| `make demo` | Parcel relay | Local MuJoCo dynamics, shared camera and live route search |
| `make apartment` | Arm and vacuum | Optional [apartment regression example](rharness/assets/apartment_plan.json) with parallel tasks, leader controls, recording and fault injection |
| [ROS 2 Jazzy setup](docs/ros.md) | Arm and vacuum | Separate processes with namespaced actions, latched manifests, camera and joint topics, TF and clock |

All profiles share the [contracts](rharness/contracts.py), [fleet scheduler](rharness/fleet.py) and [operator API](http://127.0.0.1:8000/docs). FastAPI sends JSON telemetry over `/ws` and separate MJPEG streams over `/api/cameras/{robot}/{camera}/stream`. See [extension points](docs/extensions.md) for policies, the [ROS action](ros2/src/rharness_interfaces/action/ExecuteSkill.action) and other transports.

Use one server on a trusted workstation. The CLI binds to loopback without authentication. Runs, snapshots and event history live in memory. The scheduler retains up to 24 missions and 150 events. Its zone locks apply within one harness process. Keep the ROS demo on an isolated local domain.

This is a virtual demo. The relay uses known simulator poses and idealized suction. The ROS bridge currently serves the apartment profile. Physical drivers, collision safety for hardware, trained policies, Open-RMF, Gazebo and Isaac Sim are outside this demo.

## Verify

```sh
make check
```

This builds the console, runs React component tests, checks Python formatting and lint, and runs pytest with coverage. Tests exercise real MuJoCo motion, contacts and camera rendering, a renamed workcell, route changes, a three-carrier graph, failed pickup and interrupted motion. Rendering tests check that the same seed restores the camera image after a shuffle. Loopback tests exercise HTTP, WebSocket, MJPEG, event-driven MCP completion and restarting with live clients attached. The [CI workflow](.github/workflows/verify.yml) runs the simulator on Apple Silicon and Linux. The middleware tests skip locally unless the [ROS overlay](docs/ros.md) is present.
