# Running RoboDojo with rharness

This experiment measures two questions. Can an agent infer a useful sequence from camera images and an instruction? Can a fixed manipulation policy turn that sequence into an outcome that RoboDojo verifies?

The adapter uses [RoboDojo Verified](https://github.com/RoboDojo-Benchmark/RoboDojo/tree/1c1755931445fa74c4ccf3a6dcd240fc9bf2f85e) and the [matching assets](https://huggingface.co/datasets/RoboDojo-Benchmark/RoboDojo/tree/7289160159f99f9a65d3dc56921b053e14676326/Assets). It is an optional simulator profile. The regular MuJoCo demo, its port and its package dependencies are independent.

The [pilot results](robodojo-pilot.md) include the agent timeouts and the cases where Fleet completed arm motions but the simulator awarded no points.

## Original one-plan experiment

- **System 2** sees the original head and wrist RGB images, a ruled enlargement of the head image, arm and gripper observations, and RoboDojo's short and detailed instructions. Each isolated [CLI](../benchmarks/clients.py) has the same [prompt and two MCP tools](../benchmarks/dojo/agent.py). It submits one sequence of up to 32 steps, choosing arms, targets, grasp angles, repeats and returns. The 83-second deadline includes client startup. Token counters differ between providers. Agent labels identify client–model pairs.
- **System 1** uses the actual rharness Fleet to validate and dispatch dependent actions under an exclusive workspace lock. The [direct policy](../benchmarks/dojo/skills.py) projects the selected pixel onto the estimated surface. The centered policy first tries the centroid of a compact connected region of similar color around that pixel. Both use the same public camera calibration and [URDF-based X5 kinematics](../benchmarks/dojo/motion.py). The driver samples at 25 Hz. A new observation checks terminal joint error before the next skill starts.
- **System 0** is RoboDojo's dual ARX X5 Isaac Sim environment. The [deployment adapter](../benchmarks/dojo/deploy.py) passes joint commands through the XPolicyLab WebSocket client. The simulator alone decides full success and partial credit. A successful Fleet job means its commanded arm motion reached tolerance. The gripper state in the observation is a previous command, so it cannot verify object acquisition. The simulator can finish midway through a chunk, leaving that final command unacknowledged in the driver trace.

The matching tasks are `press_by_number` (Memory) and `stack_blocks` (standard Generalization). The first separates visual counting and ordering from press and release timing. The second adds uncertain depth, two-arm reach, grasp and cumulative placement error. The same tool set and prompt apply to both. The motion layer is task-independent but deliberately limited to top-down taps, picks, placements and returns. It has no collision planner, online object tracking or cross-episode memory. These skills are for simulation only.

## Reproduce on one Linux workstation

Use two interpreters. Follow the [official installation](https://robodojo-benchmark.com/doc/usage/install-and-download/) for Isaac Sim 5.1, Python 3.11, Isaac Lab, cuRobo and assets on an NVIDIA workstation. Review [NVIDIA's license](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/installation/install_python.html#running-isaac-sim) before first use. In a fresh checkout, pin RoboDojo before installing submodules. Check that your assets match the specified revision.

```sh
git clone https://github.com/RoboDojo-Benchmark/RoboDojo.git ../RoboDojo
export DOJO="$(cd ../RoboDojo && pwd)"
git -C "$DOJO" checkout --detach 1c1755931445fa74c4ccf3a6dcd240fc9bf2f85e
git -C "$DOJO" submodule update --init --recursive
```

After the simulator installation, export `SIM_PYTHON` to the absolute path of that environment's interpreter. From the rharness checkout, prepare a separate Python 3.12 environment for Fleet, MCP and the policy server. The benchmark code lives in the checkout. Install the new deploy adapter once on the simulator side. Stop if the target directory already exists and check its contents.

```sh
(cd "$DOJO" && "$SIM_PYTHON" utils/update_embodiment_config_path.py)
mkdir "$DOJO/XPolicyLab/policy/rharness" && \
  cp benchmarks/dojo/deploy.py benchmarks/dojo/deploy.yml "$DOJO/XPolicyLab/policy/rharness/"
python3.12 -m venv .venv
.venv/bin/python -m pip install -e '.[sim,dojo,test]'
export PYTHONPATH="$DOJO:$DOJO/XPolicyLab"
.venv/bin/python -m pytest -q tests/dojo
```

Use an authenticated client on the policy host. Each scored episode invokes the selected model and sends it simulated images, robot telemetry and the task instruction. This can use quota. Keep the server on loopback. The one-frame test should be run before collecting data. Keep its directory outside scored runs.

First check that the simulator can deliver a real observation. Open the resulting `driver/trials/*/start.png` and inspect the three RGB arrays in `obs.npz`. This step makes no model calls and sends no joint commands.

```sh
.venv/bin/python -m benchmarks.dojo.run --dojo "$DOJO" --sim-python "$SIM_PYTHON" \
  --agent codex --policy direct --task press_by_number --frame-only --out evidence/probe
```

For one scored cell use the same command with `--count 3 --seed 0` in place of `--frame-only` and a new output path such as `evidence/single/codex-direct`. The [client adapters](../benchmarks/clients.py) select Codex (`codex`), Claude Code (`claude`) or Antigravity (`agy`). To add another client, give it the same two MCP tools and observation budget. Record the exact client and model identifier. Keep provider credentials on the host that runs the client.

### Run Towers with closed-loop planning

The [paired results](robodojo-feedback.md) show how the agents handled missed placements and unreachable targets on the original stacking layouts.

After the one-frame check, pass `--closed-loop` to give the agent fresh images after every skill. Use a new output directory per client, model, effort and controller. For example, run the three seed-zero layouts with Sol.

```sh
.venv/bin/python -m benchmarks.dojo.run --dojo "$DOJO" --sim-python "$SIM_PYTHON" \
  --task stack_blocks --agent codex --model gpt-6.2-sol --effort medium \
  --policy direct --seed 0 --count 3 --closed-loop --out evidence/feedback/sol-direct
.venv/bin/python -m benchmarks.dojo.summary evidence/feedback evidence/feedback.csv
```

The summary writes one row per closed-loop episode. It does not pair them with the original trials. The original experiment remains the default when the flag is omitted. Keep the two modes in separate output directories. Install the matching [deploy adapter](../benchmarks/dojo/deploy.py) even if you already have the pilot version. The policy server announces the mode at reset.

- **Observe and act.** A fresh agent session calls `observe` to see three RGB views, the enlarged head image, instructions and robot state. The [MCP tools](../benchmarks/dojo/feedback.py) accept one `act(revision, step)` at a time. Each action returns a motion receipt and updated images. If the simulator is still moving, `observe` waits for the pending result. A stale revision cannot move the arm again.
- **Recovery.** The planner can change its target, switch arms, open and park a gripper with `home`, or try a new grasp. An unreachable target returns an error with unchanged images and consumes one choice but zero commands. A completed pick records the commanded grasp depth. Only the camera views let the agent check whether the block moved. The centered controller refines a target in the image used to choose it. Its refinement algorithm and the direct controller's projection are unchanged.
- **Limits.** There is no planning deadline in this mode. The adapter polls one ongoing decision in short WebSocket calls while the simulator stays paused. A decision can outlast a request. The 32-skill limit, RoboDojo's command budget (550 for Towers), execution watchdogs and provider limits still apply. The simulator can end an episode partway through a skill. The last packet then contains a terminal view and admits no further actions.
- **Evidence.** The judge still owns the score and success flag. In each trial, inspect `turns/00.npz` and subsequent views, the matching JSON decisions and `agent.json` for image digests and timestamps. The last packet has either a stop reply or the terminal flag. The summary cross-checks packet hashes, actions, command counts and motion receipts. Elapsed time for a closed-loop client includes waiting for motion and exchanging observations. Pilot client time ended before motion began.

A paired comparison with the original pilot changes both the observation schedule and the time available to the client. It measures the combined change. Check the same layout, controller, client, model and effort on both sides, including timeouts in the original denominator.

### Comparing the max-effort models

The [max-effort comparison](robodojo-max.md) covers 24 live episodes and a separate diagnostic with two archived scenes.

The original selections remain the defaults. To repeat the max-effort comparison, use these options after the camera check. Each invocation starts a fresh client. No account settings change.

| Client | Options |
| --- | --- |
| Codex | `--agent codex --model gpt-6.3-astra --effort max` |
| Claude Code | `--agent claude --model claude-opus-5-5 --effort max` |

For the split-host setup, pass the same selection to `decide(agent, obs, model=model, effort="max")` on the client host. Keep the requested `model` and `effort` in each cell's `config.json`. The summary checks both against the decisions, including timeouts. Older records without an effort field produce a blank effort column.

To reproduce the 24 live trials using the loop below, filter the pilot matrix to Codex and Claude in the existing order, change each run key's `rd` prefix to `mx`, and add the matching `--model` and `--effort` options. Supply this filtered matrix to the summary. Use a fresh output directory.

Use distinct run directories for separate comparisons. Keep the 83-second cutoff when reproducing the original one-plan experiment. A timed-out trial still counts. Record any longer planning diagnostics separately. A plan generated from a saved observation is only evidence of planning until a simulator executes it.

### Running the original pilot

The [pilot matrix](../benchmarks/dojo/matrix.json) specifies the run order. To repeat all 36 episodes, first confirm all three CLIs are signed in. Each cell starts Isaac once. Use a fresh directory for every repetition.

```sh
.venv/bin/python - <<'PYTHON'
import json, os, subprocess, sys
from pathlib import Path
for key, task, agent, policy, count in json.loads(Path("benchmarks/dojo/matrix.json").read_text()):
    subprocess.run([
        sys.executable, "-m", "benchmarks.dojo.run",
        "--dojo", os.environ["DOJO"], "--sim-python", os.environ["SIM_PYTHON"],
        "--task", task, "--agent", agent, "--policy", policy,
        "--count", str(count), "--seed", "0", "--out", f"evidence/runs/{key}",
    ], check=True)
PYTHON
.venv/bin/python -m benchmarks.dojo.summary evidence/runs evidence/episodes.csv \
  --matrix benchmarks/dojo/matrix.json
```

The summary verifies episode counts, layout matching within each task, agent identity, observation digests, command order and the judge's aggregate scores. It accepts a single cell without `--matrix` when its parent contains only the cells to include. Retain original run folders for independent review.

## Headless and split-host execution

The pilot used a Mac for the three authenticated clients and a Linux NVIDIA host for the simulator and Fleet. With a split setup, launch `benchmarks.dojo.server --agent exchange` on the simulator host with `--policy`, `--urdf` and a new `--out` directory. Bind to loopback and point RoboDojo's client to that policy port. The [launcher](../benchmarks/dojo/run.py) shows the exact client arguments. The CLI launcher above uses the same protocol with all processes on one workstation.

For open-loop trials, use the following exchange.

1. For each new trial directory, wait for `start.png`. Transfer `obs.npz` to the agent host. It contains the public RGB views, robot state and instructions. Keep model credentials local.
2. Call `decide(agent, load_obs(path))` asynchronously. Append `order` (the zero-based episode index) and `digest` (hex SHA-256 of the unmodified archive). Send the resulting JSON to that trial's `decision.json`. Publish atomically if possible. Preserve the trial UUID across reconnects.
3. The server waits up to 110 seconds. Reserve transfer time around the 83-second client budget. On a stalled status read, reconnect to the same run, check for an existing decision and never dispatch a second plan. An exchange that misses its deadline without delivering the observation has no model result. Keep both logs and the unmodified simulator output if this happens.

For closed-loop trials, add `--closed-loop` to the exchange server. On the client host call [`play(agent, exchange, model=..., effort=...)`](../benchmarks/dojo/feedback.py) once per trial. Implement `Exchange.read(revision)` by waiting for and transferring the exact bytes of `turns/NN.npz` from that trial. Implement `Exchange.write(revision, reply)` by atomically publishing `turns/NN.json` in the same directory. Use two-digit, zero-based revision numbers. On reconnect verify an existing reply byte for byte before acknowledging it. A missing or corrupt transfer is an infrastructure error. Record the returned session result as `agent.json`, adding the trial's zero-based `order` and SHA-256 `digest` of the original `obs.npz`. Keep the client host connected throughout execution.

On the tested T4, the vendor's GLX Vulkan loader failed to enumerate the GPU. Using NVIDIA user-space libraries matching the installed driver, the NVIDIA EGL vendor manifest and an EGL-backed Vulkan ICD allowed `vulkaninfo --summary` to identify the T4. Verify the physical GPU before starting Isaac. Set `MPLBACKEND=Agg` for headless runs so inherited notebook settings cannot break the Isaac Lab task import. Install system FFmpeg with libx264. The [first launch compiles shaders](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/installation/install_container.html). Preserve the cache between probes, check for actual rendering, and inspect all three images before scoring. A healthy startup log alone cannot verify a camera.

## Reading the evidence

For an episode, retain the original observation archive, model selection, accepted plan or error, Fleet events, command chunks, simulator videos and `judge/_result.json`. Each detail row has a boolean success and normalized score. Multiply the latter by 100 once. A partial tower may earn credit without a complete success. A timeout or rejected plan that reaches the terminal judge stays in the denominator. Exclude setup checks, preserve infrastructure failures separately, and investigate missing or unmatched layouts before comparing.

The [current Agent Track](https://robodojo-benchmark.com/leaderboard/agent-rule) has 1,700 episodes across four dimensions for a full seed. A pilot on these two tasks cannot establish a leaderboard rank. The [Zhang et al. experiment](https://arxiv.org/abs/2609.24170) included the Open dimension and a different feedback loop. Compare the same task variant directly, report the sample counts, and distinguish a full system comparison from a causal claim about models. Model clients, motion interfaces, sampling and available feedback all affect results.
