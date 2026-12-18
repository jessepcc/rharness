# What fit inside 83 seconds?

17 December 2026 · RoboDojo in Isaac Sim 5.1 · Two simulated ARX X5 arms

**Astra succeeded in two of twelve live episodes. Opus timed out on all twelve.** Nineteen of the 24 trials ran out of time before either arm moved. A separate replay showed what the deadline could hide. Given the initial camera views and state from a prior stacking trial, Astra returned a plan in 256.5 seconds. Replayed in the simulator, it built the full tower and earned 100 points.

[Setup and settings](robodojo.md#comparing-the-max-effort-models) · [Original pilot](robodojo-pilot.md) · [24 live episodes](robodojo-max.csv)

## Matched runs

The first two rows come from the earlier pilot. The last two come from fresh sessions. Each row includes six button trials and six stacking trials. The mean score includes every timeout. A partial stack earned 15 points. A full task earned 100.

| Client and model | Effort | Plans | Button wins | Towers | Partial stacks | Timeouts | Mean score |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Codex · GPT-6.2 Sol | medium | 12/12 | 2/6 | 0/6 | 6 | 0 | 24.17 |
| Claude Code · Sonnet 5.5 | medium | 12/12 | 2/6 | 0/6 | 4 | 0 | 21.67 |
| Codex · GPT-6.3 Astra | max | 5/12 | 2/6 | 0/6 | 0 | 7 | 16.67 |
| Claude Code · Opus 5.5 | max | 0/12 | 0/6 | 0/6 | 0 | 12 | 0.00 |

Each client saw the task instruction, arm state, three RGB frames and the same grid overlay format through MCP. Each episode allowed one accepted action sequence. The 83-second client budget included startup and exit. All 19 timeouts reached `observe` and none reached `submit`. No stacking plan arrived in time. Neither max-effort model moved a block in the live trials.

Three layouts per task recurred under the direct and centered controllers, with seed 0. Each layout and controller combination started a fresh client. Direct uses the chosen pixel. Centered can refine that point using nearby color. The simulator alone judged outcomes. Each paired run matched the earlier task, controller, layout, instruction and initial robot state. The largest per-view mean absolute pixel difference was 1.52 levels on a 0–255 scale.

## Why five correct counts yielded two successes

All five Astra button plans that ran requested the right counts. Video analysis detected 35 left-red and 29 middle-red press-and-release cycles. The two successful plans used the right arm for both the middle red button and the adjacent blue confirmation. Both used the centered controller.

In all three failed executions, the left arm worked the middle button while the right stayed above blue. The recordings ended 12 or 13 commands into a planned 23-command final confirmation. The middle cap shifted 74–79 pixels in the left wrist view with the commanded left joints fixed. This matches the interference pattern in the earlier pilot. The video cannot establish contact force or the exact reason the judge stopped. Arm choices, target estimates and controllers all varied.

## What a longer planning window changed

In a [separate diagnostic](robodojo-max-replays.csv), each client received the same two archived layout 0 observations from the earlier pilot, one per task. The limit was 900 seconds. Each completed plan was copied unchanged into a fresh instance of the matching simulator layout using the direct controller. Before motion, the replay checked the initial state, instructions and camera similarity. These four requests sit outside the 24 live trials.

| Saved layout 0 | Model | Client time | Replay outcome |
| --- | --- | ---: | --- |
| Stacking | Astra | 256.5 s | Success, 100/100 |
| Stacking | Opus | 900.2 s | Timeout, no plan to replay |
| Buttons | Astra | 57.2 s | Success, 100/100 |
| Buttons | Opus | 337.7 s | Success, 100/100 |

Both button plans put the right arm on the middle button. Opus returned the left arm home after the first group. Astra left that return until the end. Both earned full credit. Each model had a single input for this task.

The stacking comparison uses the exact observation on which Sol earlier earned 15 points. Sol and Astra chose the same right-arm pick, place, pick, place sequence. For the final placement, Sol estimated the top of the support at 53 mm and Astra estimated 68 mm. Their selected pixels and earlier heights also differed. The judge awarded Astra full credit during the return to origin. The left arm had remained at home. This single matched scene cannot isolate the effect of height, model or reasoning budget.

## How to interpret the run

For an 83-second fleet deadline, the medium-effort baselines submitted more plans and earned greater mean scores. A longer window is worth testing for precision stacking. This comparison changed model and effort together, and each provider uses its own effort scale. Network and CLI latency also count. Six distinct scenes and one trial per model, controller and scene limit how far these results generalize.

Codex 0.177.4 and Claude Code 2.1.330 ran on an Apple Silicon Mac with requested models `gpt-6.3-astra` and `claude-opus-5-5`. Live CLI checks confirmed access. The per-episode records show the requested configuration. Provider routing was not independently verified. A standard Colab T4 ran the same pinned RoboDojo and XPolicyLab revisions and the same 187 assets as the pilot. Two support packages changed, markdown-it-py from 4.3.0 to 4.4.0 and tqdm from 4.70.1 to 4.70.2.

All 72 live camera files decoded. Their 4,878 frames reconcile with 1,602 executed commands and one initial frame per camera per episode. Each timeout produced three single-frame files. Twenty status reads stalled during the live matrix. The bridge reconnected to the same session. For each of the 24 episodes, the Mac and the T4 agreed on the observation hash, decision and episode order. No live trial was dropped or replaced.

The three diagnostic replays contributed nine more videos, 2,304 frames and 765 commands. The fresh renders had the same instructions and initial robot state as the archived inputs. Their largest per-view mean absolute difference was 0.87 levels.
