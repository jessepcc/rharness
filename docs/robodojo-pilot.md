# Three agents at one simulated workbench

16 December 2026 · [How to repeat the experiment](robodojo.md) · [All 36 episodes](robodojo-pilot.csv)

**The harness ran the full 36-episode pilot. Nine episodes succeeded, ten earned partial credit and seventeen scored zero.** All the full successes were on the counting task. No agent completed a three-block tower. The two tasks exposed different problems with arm clearance, reachability and time to first action.

These are local runs of the [RoboDojo simulator](https://github.com/RoboDojo-Benchmark/RoboDojo/tree/1c1755931445fa74c4ccf3a6dcd240fc9bf2f85e). The organizers have not certified these results. Six distinct task layouts recur across the 36 episodes. A single episode moves a three-layout success rate by 33 percentage points.

## What changed between runs

Three CLI clients ran on a native arm64 Mac. RoboDojo, its XPolicyLab client and the rharness Fleet ran on one Linux Tesla T4. Each client saw the task instructions, state of both X5 arms, three RGB views and a labeled enlargement of the head view. It could submit one plan through MCP. The 83-second budget covered client startup through exit. The simulator received sequences of 25 Hz joint commands and judged the resulting scene.

For each agent, the direct controller projected its chosen pixel at its estimated surface height. The centered controller tried to refine that pixel using the centroid of a compact region of similar color. Everything else in the motion layer stayed fixed. Each cell used fresh planning on seed 0, layouts 0, 1 and 2, in the [recorded order](../benchmarks/dojo/matrix.json). Agents could choose different actions under both policies. This measures the full combination of client, model and controller.

### Per-agent results

The score is the mean of RoboDojo's simulator scores on a 0–100 scale. Success counts require the complete task. Median elapsed time includes deadlines and MCP startup and shutdown.

| Client and requested model | Buttons, wins | Stacking, wins | Two-block scores | Timeouts | Mean score, 12 runs | Median client time |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Antigravity 1.5.30 · `gemini-4-neon-medium` | 5/6 | 0/6 | 0 | 7 | 41.67 | 83.16 s |
| Codex 0.177.4 · `gpt-6.2-sol` | 2/6 | 0/6 | 6 | 0 | 24.17 | 33.54 s |
| Claude Code 2.1.330 · `claude-sonnet-5-5` | 2/6 | 0/6 | 4 | 0 | 21.67 | 16.08 s |

All seven timeouts occurred with Antigravity. It finished five of six button episodes and succeeded on all five. It ran out of time on every stack episode before motion. There is no evidence here about the quality of a completed Gemini stacking plan. On a separate public training image, a 160-second diagnostic allowed a plan to finish in 124.8 seconds. That diagnostic had no simulator score.

### Per-policy results

Each entry shows **mean score / full successes** over three episodes. Stacking awards 15 points for a two-block stack with the gripper open and 100 for completing the tower and returning the arms home.

| Agent | Buttons direct | Buttons centered | Stack direct | Stack centered |
| --- | ---: | ---: | ---: | ---: |
| Antigravity | 100 / 3 | 66.67 / 2 | 0 / 0 | 0 / 0 |
| Codex | 33.33 / 1 | 33.33 / 1 | 15 / 0 | 15 / 0 |
| Claude Code | 66.67 / 2 | 0 / 0 | 5 / 0 | 15 / 0 |

Direct produced 6/18 successes and a 36.67 mean score. Centering produced 3/18 and 21.67. Centering had more partial stacks, six versus four. Differences in the plans and one extra timeout in the centered condition preclude a causal estimate of the pixel refinement.

## What the cameras revealed

**Counting was accurate on all 17 button plans that ran.** The cards read 1 and 9, 8 and 7, then 9 and 3. Across the recordings, a post-run image analysis counted 107 complete left and 105 complete middle red-button cycles, matching the plans. All eight failures with motion left the right arm above blue while the left pressed the middle button. In the nine successes the right arm either moved away first or handled the middle button itself.

The failures ended 12–13 commands into the last blue approach. The commanded left joint positions stayed fixed, yet the middle cap shifted 73–81 pixels in the left wrist view. In the fixed head view the middle button appeared to dip again before the second visible blue depression. This is consistent with mechanical interference. The recordings end before a further release and lack force data. They cannot prove a collision, a counted extra press or the exact reason the judge stopped.

**Stacking exposed a gap between reaching a pose and moving the object.** On layout 0, both Claude plans completed all seven motions. The direct run scored 0 and the centered run 15. The pick order changed too. On layout 2, all four stacking plans that ran encountered an unreachable jaw target. Three already had a two-block stack. The controller reports motion errors, and the official task judge independently awards any physical progress.

## How much of the harness was verified

- The Mac and the GPU host agreed on source hashes for the shared code. The one-frame probe captured three distinct 640 × 480 RGB views and finite robot state, with no motion. It is excluded from the 36.
- The same task and layout always had matching instructions and initial state. Average absolute differences against the first rendering of each view were at most 1.17 levels on a 0–255 channel scale. Each recorded observation matched its own agent-input digest.
- Of 36 decisions, 29 yielded motion. Fleet dispatched 161 command chunks and received 144 endpoint observations. The other 17 stopped inside the last chunk when the simulator terminated the episode. The corresponding `running` entries are trace snapshots. The simulator decides the outcome.
- All 108 camera files decoded, totaling 23,160 frames. Each view recorded one initial frame and one per executed action. This reconciles with 7,684 logged control steps across episodes. The 21 single-frame files belong to the seven timeouts. Video time is simulated time.
- One remote status read stalled in the Antigravity centered button run before the Mac received layout 2. The first attempt recorded no agent call and no motion for that layout. We retained the raw run, resumed via RoboDojo's manifest with the original layout 0 and 1 records and videos, and delivered layout 2 once. The original client timeout on layout 0 still counts. Only the missing transport event was replaced. The recovered layout succeeded. Counting the interrupted transport attempt as a failure instead would give 8/36 full successes.
- On the Mac, `make check` passed 186 Python tests with eight skips and all 12 frontend tests. With the benchmark dependencies and pinned XPolicyLab checkout the Python suite passed 223 tests with the two ROS 2 tests skipped. These suites overlap. The live experiment exercised the split-host path. The single-host launcher was tested with a shell fixture and recorded input.

## How the results compare with published work

The [simulation leaderboard](https://robodojo-benchmark.com/leaderboard?bench=sim) snapshot dated 14 December 2026 reports the following **score / success rate** for the same task variants. The pilot rows pool the two policies per agent, six episodes per task. The board uses larger samples and different systems.

| System | Press by number | Stack blocks, standard |
| --- | ---: | ---: |
| rharness + Antigravity | 83.33 / 83.33% | 0 / 0% |
| rharness + Codex | 33.33 / 33.33% | 15 / 0% |
| rharness + Claude Code | 33.33 / 33.33% | 10 / 0% |
| GPT-6 Astra | 70 / 70% | 89.8 / 88% |
| GPT-5.5 | 0 / 0% | 0.6 / 0% |
| π0.5 | 0 / 0% | 22.53 / 13.33% |
| PhysBrain-1.5-VLA-3B | 74.67 / 75% | 98.87 / 99% |

The biggest gap is stacking. [Zhang et al.](https://arxiv.org/pdf/2609.24170) used a geometric planner and allowed repeated model calls with motion feedback, normally up to 100. Here the agent got one initial observation and no visual feedback during execution. GPT-6 Astra and GPT-6.2 Sol are different models. The [current Agent Track](https://robodojo-benchmark.com/leaderboard/agent-rule) spans 1,700 episodes per seed. The pilot mean of 29.17 is an average over these two tasks, with no basis for an overall leaderboard rank.

## The next experiments

1. Isolate clearance. Run a controlled diagnostic with identical geometry and button counts, independently varying each arm's retreat. Log contacts, measured joint positions and switch travel.
2. For stacking, allow a new camera observation after each placement. Measure grasp retention, regrasp attempts and final stability under the same total time budget.
3. Test planning latency separately. Give all clients the same longer deadline, then use new layouts to measure how often they act and how often they succeed after acting.

Since then, the [closed-loop study](robodojo-feedback.md) ran item 2, but it removed the deadline instead of holding the time budget fixed, so it measures both changes together. The [max-effort replays](robodojo-max.md#what-a-longer-planning-window-changed) gave two models 900 seconds on one saved scene per task. Item 1 and the full version of item 3 have not been run.
