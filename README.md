# rharness

Run a virtual arm and vacuum from a single goal. An external agent submits skills over MCP, a deterministic scheduler owns the handoff, and a local dashboard shows both robots, their cameras and the task graph.

The included mission is **“Tidy the desk and vacuum the floor.”** The arm sorts three blocks while the vacuum cleans the living room. Both jobs must succeed before the vacuum can enter the desk area. The default demo takes about 20 seconds on a machine that can render both cameras in real time.

## Run the virtual demo

From a checkout, use Python 3.12, Node.js 22 or newer, npm and Make. On headless Linux install EGL and a graphics driver. For example, Ubuntu 24.04 supports the following setup.

```sh
sudo apt-get install python3-venv libegl1 libgl1-mesa-dri make
make demo
```

Open [the console](http://127.0.0.1:8000) and select **Start demo**. The first run installs Python dependencies into `.venv` and builds the React app. Set `PYTHON=python3.12` when the default interpreter differs. For an accelerated run use `make demo SPEED=3`. On a Linux host without a GPU, try `LIBGL_ALWAYS_SOFTWARE=1 make demo`.

The local profile uses one headless MuJoCo scene. It needs no ROS installation, API key or model server. **Start demo** resets the local scene and runs a saved task graph. For a free-form goal use a connected agent as described below.

### Try the controls

- Select **Take over** while the arm is sorting. The arm pauses and keeps the desk reserved. The vacuum can finish the living room. Select **Record**, use the direction and gripper controls, then download the JSON demonstration. **Resume autonomy** uses the current scene. The original task deadline continues during takeover.
- Select **Simulate fault** while the arm is running. Its task fails and the desk sweep is blocked. The living-room sweep continues. After it finishes, use **Start demo** for a clean replay.
- Cancel an individual task or the whole mission. A stopping robot holds its zones until its driver confirms a terminal result. If the stop cannot be confirmed, the scheduler quarantines the robot and its zones. For this virtual demo, stop the simulator and restart both processes to clear a quarantine.

## Connect an agent

Start the harness first. Its Streamable HTTP MCP endpoint is [http://127.0.0.1:8000/mcp](http://127.0.0.1:8000/mcp). Use the client of your choice. From the repository root, run one of the following.

```sh
# Codex
codex mcp add rharness --url http://127.0.0.1:8000/mcp

# Claude Code
claude mcp add --transport http rharness http://127.0.0.1:8000/mcp
```

The project links both clients' skill folders to [the fleet skill](skills/rharness/SKILL.md). Start a new client session in this checkout. If symlinks are unavailable, point the agent directly at the skill file.

> Use rharness to tidy the desk and vacuum the floor. Inspect both cameras, run independent work in parallel and verify the result. Tell me what remains if anything fails.

The agent chooses a plan. The server never parses the goal into robot commands. `list_robots` returns each policy, its allowed parameters and required zones. `get_world_state` returns poses, recent tasks, locks and an event cursor. `get_snapshot` returns a camera image. Use `dispatch_skill` for a single action, `dispatch_plan` for a DAG and `cancel_skill` to stop a task or mission. `wait_for_event` wakes on terminal results, scene changes or faults. Progress travels to the dashboard separately.

The dashboard shows the server's advertised tools, online namespaces and observed tool calls. Use `.venv/bin/python -m rharness --agent "my agent / model"` to label the connected runtime. The model label is operator-supplied. Private model reasoning and a client's internal context are unavailable to the server.

## Choose a backend

| Profile | Runs where | Behavior |
| --- | --- | --- |
| [Local simulation](docs/simulation.md) | One process with a dedicated rendering thread | Virtual SCARA, virtual vacuum, two cameras, teleoperation, recording and fault injection |
| [ROS 2 Jazzy](docs/ros.md) | ROS action servers and the web harness in separate processes | Same virtual scene and policies, namespaced actions, latched manifests, camera and joint topics, TF and clock |

The ROS profile accepts only the two virtual MuJoCo namespaces by default. In that profile re-launch the virtual scene to restore the initial arrangement. Operator takeover and recording are local simulation controls.

## Architecture and scope

- **System 2** uses the MCP and [plan contracts](rharness/contracts.py). The [scheduler](rharness/fleet.py) validates a whole plan before execution, derives zones from registered skills and reserves each robot and all its zones together. Locks span concurrent missions in one harness process.
- **System 1** uses the [virtual policies](rharness/sim.py) or [ExecuteSkill action](ros2/src/rharness_interfaces/action/ExecuteSkill.action). Local replacements supply a manifest and a step iterator. See [extension points](docs/extensions.md).
- **System 0** uses MuJoCo joint transforms, synthetic cameras and geometric verification. The arm follows inverse-kinematics waypoints with idealized suction. The vacuum checks dirt markers and sampled coverage. This is a kinematic demonstration with known poses and fixed furniture.
- **Operator console** uses FastAPI and React. `/ws` carries JSON telemetry. MJPEG feeds use `/api/cameras/{robot}/{camera}/stream`. The [HTTP API](http://127.0.0.1:8000/docs) exposes further controls.

Use one server process on a trusted workstation. The CLI binds to loopback and has no authentication layer. Runs, snapshots, event history and the latest recording live in memory. The scheduler retains up to 24 missions and 150 events. It has no cross-process lock service. Keep the ROS demo on an isolated local domain.

This release focuses on virtual coordination. Physical drivers, torque and collision controllers, physical leader-arm input, trained policies, Open-RMF, Gazebo and Isaac Sim are outside the implemented demo. No safety or hardware readiness claim is made.

## Verify

```sh
make check
```

This builds the console, runs React component tests, checks Python formatting and lint, and runs pytest with coverage. The tests exercise real MuJoCo camera rendering, motion and placement, parallelism, exclusivity, cancellation races, timeouts, heartbeat loss, manual takeover, an MCP client, WebSocket telemetry and MJPEG delivery. The ROS middleware test skips unless the ROS overlay is present. [ROS setup and test instructions](docs/ros.md) and [the CI workflow](.github/workflows/verify.yml) cover that environment.
