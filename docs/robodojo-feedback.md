# Can two robot arms recover from a missed placement?

17–18 December 2026 · RoboDojo Towers · Two simulated ARX X5 arms

**The agents completed 19 of 30 towers with feedback, up from 0 of 30 on the same layouts.** The mean score rose from 5.00 to 67.33 out of 100. The new setup allowed each agent to inspect a move, revise the next one and take longer than 83 seconds to plan. We changed both conditions together, so these trials measure their combined effect.

The comparison includes two Opus sessions that ended before the model saw the scene. Both scored zero. Separate repeats after access returned scored 100 each.

[Run the comparison](robodojo.md#run-towers-with-closed-loop-planning) · [Paired data](robodojo-feedback.csv) · [Original pilot](robodojo-pilot.md) · [Max-effort study](robodojo-max.md)

![Matched simulator scores by layout and controller](robodojo-feedback.png)

## Matched results

Each row lists scores in layout order, 0, 1, 2. The direct controller uses the selected pixel. The centered controller can refine it using nearby pixels of similar color. The final column counts the simulator's success flags. RoboDojo can award 15 points for a two-block stack with open grippers, including one that falls later. Success also requires a complete tower and a return to the starting poses.

| Client and model | Effort | Controller | One plan | Feedback | Complete |
| --- | --- | --- | ---: | ---: | ---: |
| Claude Code · Opus 5.5 | max | direct | 0 / 0 / 0 | 100 / 100 / 15 | 2/3 |
| Claude Code · Opus 5.5 | max | centered | 0 / 0 / 0 | 0 / 0 / 15 | 0/3 |
| Antigravity · Gemini 4 Neon | medium | direct | 0 / 0 / 0 | 100 / 100 / 15 | 2/3 |
| Antigravity · Gemini 4 Neon | medium | centered | 0 / 0 / 0 | 100 / 100 / 15 | 2/3 |
| Claude Code · Sonnet 5.5 | medium | direct | 0 / 15 / 0 | 100 / 100 / 0 | 2/3 |
| Claude Code · Sonnet 5.5 | medium | centered | 15 / 15 / 15 | 15 / 15 / 15 | 0/3 |
| Codex · GPT-6.2 Sol | medium | direct | 15 / 15 / 15 | 100 / 100 / 15 | 2/3 |
| Codex · GPT-6.2 Sol | medium | centered | 15 / 15 / 15 | 100 / 100 / 100 | 3/3 |
| Codex · GPT-6.3 Astra | max | direct | 0 / 0 / 0 | 100 / 100 / 100 | 3/3 |
| Codex · GPT-6.3 Astra | max | centered | 0 / 0 / 0 | 100 / 100 / 100 | 3/3 |

Across these 30 pairs, the original runs earned 10 partial scores. The closed-loop runs earned 8. 27 of 30 closed-loop sessions finished without a client error. Every judged trial remains in the totals, including early stops.

We matched seed 0, layout, client, requested model, effort and controller. Of the 12 original trials where the agent submitted a plan on time, 7 became full towers under the new setup. Of the 18 that timed out before moving, 12 became full towers. The separate 256.5-second Astra replay from the earlier study is outside both groups.

Layout 0 finished with 8/10 full towers, layout 1 with 8/10 and layout 2 with 3/10. The direct controller completed 11/15 towers and the centered controller 8/15. The clients often picked different moves, so the controller totals alone cannot establish which projection method works better.

## The arm reached its target. The block missed twice.

On layout 0 with the direct controller, Sonnet put white on purple. Its first two attempts to add yellow left the block on the table. Both times the controller reported that the arm had reached its joint targets. The head camera showed the block on the table.

The head-camera targets for the three picks were (467, 217), (425, 309) and (443, 340). For the third attempt Sonnet changed the grasp angle from 0° to 20° and the estimated support height from 80 to 65 mm. It also changed its placement target. The tower stood and the judge awarded 100 points. The earlier plan on this layout had completed seven arm motions for zero points. Several commands changed together, so the example cannot isolate which adjustment mattered.

To check what the retries changed, we ran three more simulations without a model. Each replay used the recorded commands through one of the three placements and then the original return-home skill. Before that return, every joint command matched the corresponding part of Sonnet’s trace. The three replays sit outside the agent totals.

| Last placement replayed | Return began | Executed commands | Judge |
| --- | ---: | ---: | ---: |
| First attempt | 6.80 s | 183 | 15 |
| First retry | 9.52 s | 251 | 15 |
| Second retry | 12.40 s | 317 | 100 |

Only the replay that included the third attempt earned full credit. This test isolates what the extra moves accomplished. It cannot tell us whether Sonnet would have chosen those moves without seeing the misses.

## A partial rebuild with the centered controller

Sonnet also tried layout 0 with the centered controller. It built a different base. At command 80, white sat on yellow. By command 166, after Sonnet tried to add purple, all three blocks were on the table. At command 471 the arm was home, white was back on yellow and purple was beside them. The controller acknowledged all 13 motions. The task judge awarded 15 points.

## A handoff through the shared workspace

On layout 2, Astra's first four attempts to reach purple failed inverse kinematics. All four returned the error and unchanged scene without advancing physics. The left arm then put the dark block on white. After further grasp attempts, the right arm moved purple toward the center of the table and withdrew. Astra then selected head-camera pixel (304, 280) for a left-arm pick. The left arm placed purple on top. The agent chose the transfer point during the run.

The judge awarded 100 points. The session lasted 665.1 seconds, including motion and transfers. The recording shows 442 commands at 25 Hz, or 17.68 seconds of simulated motion. In the direct runs on this same layout Sol received ten unreachable-target errors and earned 15 points. Sonnet received six and earned zero. Fresh images give the planner another chance, while the motion controller still enforces its reach limits.

With the centered controller, Astra reached the same outcome after five rejected targets. Its requested transfer point moved from (305, 285) to (310, 284) in the 640 × 480 head-camera view. Astra completed all six trials. Sol also finished layout 2 with the centered controller, using 30 choices, 15 rejections and 538 of the 550 available commands.

## When neither arm could pick up purple

On centered layout 2, Opus placed white on the dark block. It then tried to grasp purple with each arm. It changed the angle, height and target pixel, and returned the left arm home. The controller rejected five picks as unreachable. The head camera showed the two-block stack and purple still on the table. The judge awarded 15 points after 99 commands. Opus had seen nine observations in 36 minutes and 39 seconds. Removing the planning deadline left the reach constraints in place.

## Rebuilding after the blocks separated

On Gemini’s first direct layout, the head view after step 4 showed all three blocks back on the table. After step 8, white was on yellow. Gemini picked up purple at a new location, put it on top and returned the arm home. The simulator awarded 100 points. That session took 632.1 seconds, including transfer and motion. The original client had timed out without moving.

## Moving the base first

Sol's direct run on layout 0 changed the construction order. In the original trial the first placement put white on yellow and the judge awarded 15 points. With feedback, Sol moved white to a clear patch of the table, added purple, then yellow. The second trial earned 100 points. Sol changed the plan between trials. Sonnet’s two visible misses and subsequent actions give stronger evidence of recovery within a single trial.

## What the Opus scores include

On direct layout 2, Opus built a two-block stack. The controller rejected the next pick as unreachable. Claude Code then exited with status 1 after 89 commands. The judge awarded 15 points. The log does not establish the cause of that exit.

On centered layouts 0 and 1, Claude Code stopped before the first MCP call. Both zeros count toward the 30 pairs. We repeated each blocked layout once with a fresh client after access returned. These two additional trials are outside the comparison.

| Centered layout | First saved result | Cause | Repeat score | Repeat duration | Commands |
| --- | ---: | --- | ---: | ---: | ---: |
| 0 | 0 | Claude usage limit | 100 | 1,987 s | 288 |
| 1 | 0 | Connection failure | 100 | 883 s | 164 |

We waited for the usage limit to reset before repeating layout 0. For layout 1, a connection test reproduced timeouts and refused connections in Claude Code. Both Claude models responded when a temporary local relay on the Mac forwarded their encrypted connections to the same service. We used it for the remaining Claude trials, keeping the model settings, prompts and simulator traffic unchanged. The cause of the direct connection failure is still uncertain.

## What the clock measures

The original experiment allowed one observation and one submitted sequence, with 83 seconds for client startup, planning and exit. That deadline was a choice in the harness. The new mode leaves planning time open. One fresh CLI session per episode sees the head and both wrist views, robot state, instructions and the previous motion receipt. It submits one skill per decision. While the agent plans, physics pauses. Stale or repeated replies cannot dispatch the same revision twice.

Astra took 94.4 seconds to request its first pick on direct layout 0. Of the 28 sessions that took an action, 5 first acted after 83 seconds. The median closed-loop client session took 362.8 seconds, ranging from 8.9 to 2199.2 seconds. Session time includes waiting for motion and exchanging images. The original planning timer stopped before execution.

Both modes allow 32 skill choices and 550 simulator commands per episode. An unreachable target uses one choice and zero commands. A pick receipt records a commanded grasp. The cameras show whether the object moved. The centered controller uses the latest frame for the same color refinement rule.

## Verification and limits

- This simulation covers only three distinct scenes. Multiple runs on one scene do not represent independent new layouts. Each client, controller and layout combination contributes its first saved judge record. We kept every verified zero, partial score and success. The same motion algorithms, task judge and robot description were used throughout. The updated server and prompt support a decision after each skill. A further control would let one-plan clients take unlimited planning time on the same inputs.
- The Apple Silicon Mac hosted Codex 0.177.4, Claude Code 2.1.330 and Antigravity. Standard Colab T4 sessions ran Isaac Sim 5.1 and Fleet. We checked the same 187 asset hashes and pinned simulator revisions. Before the final five trials, we restored qpsolvers 4.13.0 and repeated the camera test. All 241 simulator and 19 policy package entries matched the earlier environment. Initial states and instructions matched. The largest mean absolute difference between paired starting views was 1.45 levels on the 0–255 RGB scale. Backend model routing was outside the experiment's visibility.
- Antigravity updated during the first Gemini session. File timestamps and launch times suggest that direct layout 1 ran on 1.6.0. The launcher had checked 1.5.32 at the start of that group. We retained the affected success, verified the original binary by hash and used a private copy of 1.5.32 for the four remaining Gemini sessions.
- We decoded 90 new camera files with 23,340 frames. Each has one initial frame plus one per executed command. The logs contain 7,750 commands, 284 choices, 64 zero-motion rejections and 312 observations returned to clients. Every choice references the hash of the observation shown before it. 284 of 284 post-action views were returned to the client.
- RoboDojo ended 19 successful episodes before the final motion finished its planned waypoints. A shortened return can leave a joint error in the final receipt. We retained the last receipt and used the independent simulator success flag for the outcome.
- An earlier Sonnet session was interrupted at the operator's request after six actions. It has no judge result and was excluded. Sonnet restarted from the initial scene in a fresh session. The Mac later ran low on power after Gemini’s second direct trial. We released the T4, then restored the two judge records using RoboDojo’s resume manifest. We checked the six recording hashes and started on layout 2. No physical robots were involved.
- A later Colab session disappeared before we could save two Opus results. For centered layout 1 the Mac held a terminal observation after 226 commands. For layout 2 the connection failed after five actions and 92 commands. Neither trace had a saved judge record. The terminal observation alone cannot establish the score. We archived both, restored the judge record and three recordings for layout 0, then launched fresh clients for layouts 1 and 2. We saved the judge and recordings between layouts for the remaining trials.

## The data file

[robodojo-feedback.csv](robodojo-feedback.csv) has one row per pair. The `open_*` columns describe the original one-plan trial, and the `closed_*` columns the closed-loop trial on the same layout, client, model, effort and controller.

| Column | Meaning |
| --- | --- |
| `key` | Closed-loop run ID: `fb` followed by the original run ID. |
| `baseline` | Original run ID. `rd…` runs are in [robodojo-pilot.csv](robodojo-pilot.csv) and `mx…` runs in [robodojo-max.csv](robodojo-max.csv). |
| `layout`, `policy` | Seed-0 layout (0, 1 or 2) and controller (`direct` or `centered`). |
| `agent`, `model`, `effort` | Client (`codex`, `claude`, or `agy` for Antigravity), requested model and effort. |
| `open_score`, `closed_score` | Judge score from 0 to 100. |
| `open_success`, `closed_success` | Simulator success flag, 1 or 0. |
| `open_error`, `closed_error` | `timeout` when an original trial hit 83 seconds, or the client error in a closed-loop session. Blank otherwise. |
| `open_client_s` | Original client time from startup to exit, before any motion. |
| `closed_session_s` | Whole closed-loop session, including motion and image exchange. |
| `first_action_s` | Seconds until the first skill choice. Blank when the agent never chose one. |
| `closed_views` | Observations returned to the agent. |
| `attempts`, `moved`, `rejected` | Skill choices, the choices that moved an arm, and the choices rejected without motion. `attempts` = `moved` + `rejected`. |
| `ik_rejections` | Rejections for an unreachable target. In these trials every rejection was one. |
| `executed_commands` | 25 Hz joint commands the simulator ran. |
| `camera_mae_max` | Largest mean absolute difference between the two trials' starting views, on the 0–255 scale. |
| `closed_exchange_s`, `updated_after_rejection` | Their definitions were not recorded. This report does not use them. |

The open columns match the pilot and max-effort files row for row. The closed columns are the record of the closed-loop runs. The raw closed-loop recordings and the step that paired the two sides are not in the repository, so these columns cannot be regenerated and stand as recorded. For a new run, [`benchmarks.dojo.summary`](../benchmarks/dojo/summary.py) summarizes each mode in its own file.
