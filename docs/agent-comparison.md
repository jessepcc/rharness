# Who chooses the handoff pad?

> **Historical.** These trials ran on 15 December 2026, before commit 3f5856c removed server-side planning. Goal mode (`deliver_parcel`), the fleet's route planner and the route preview no longer exist; the agent now chooses every handoff. The results stay as a record of that design change, and only the plan-mode condition can be rerun on current code. A rerun gets the same 12 plan cases (layout, blocked pad and prompt level) in a different order, because the goal cases are no longer shuffled in; [`tests/test_baseline.py`](../tests/test_baseline.py) checks both against the recorded schedule.

On 15 December 2026, three command-line agents drove the simulated two-arm relay on an Apple M2 Pro. **All 72 primary deliveries succeeded.** The fleet chose the shortest open route in 36 of 36 goal dispatches. The agents did so in 30 of 36 plans. All six longer routes came from the brief prompt, which specified delivery and verification but left distance open.

The conclusion then was to send routine deliveries to the fleet's planner. That planner is gone, so the agent now plans every delivery, and the lesson that carries forward is to state the objective. A separate 12-run follow-up asked for minimum distance in five additional words. All 12 chose a shortest route.

## Client comparison

| Client | Planner | Delivered | Shortest | To dispatch (s) | Motion (s) | Full session (s) | MCP calls |
| --- | --- | --- | --- | --- | --- | --- | --- |
| Claude Code | Fleet plans | 12/12 | 12/12 | 5.30 | 2.97 | 12.39 | 5 |
| Claude Code | Agent plans | 12/12 | 10/12 | 7.15 | 2.92 | 13.95 | 5 |
| Codex | Fleet plans | 12/12 | 12/12 | 11.77 | 2.97 | 22.84 | 6 |
| Codex | Agent plans | 12/12 | 10/12 | 16.99 | 2.91 | 29.32 | 6 |
| Antigravity | Fleet plans | 12/12 | 12/12 | 20.10 | 2.97 | 36.61 | 4 |
| Antigravity | Agent plans | 12/12 | 10/12 | 38.92 | 2.90 | 56.96 | 4 |

Times and tool counts are medians over 12 sessions per row. The [trial CSV](agent-trials.csv) has a row per session. The primary comparison uses only rows where `cohort` is `main`.

- **To dispatch** measures elapsed wall time from launching the client until the fleet accepts a mission.
- **Motion** covers acceptance through the second terminal task event, with the simulation set to 3×.
- **Full session** runs from client launch through exit, including model requests, MCP calls, motion, verification and reporting. Medians in each column are computed separately.
- **Delivered** requires a single successful run, a verified release at the other dock and no remaining holder, lock or quarantine. The audit also checked both grips, the intermediate release and the dependency chain. Each of the 84 sessions used event waiting, received a terminal world and returned the correct run ID.

## What the prompt changed

| Agent prompt | Words | Delivered | Shortest | Open scenes | Blocked scenes | Median session (s) |
| --- | --- | --- | --- | --- | --- | --- |
| Brief | 38 | 12/12 | 6/12 | 0/6 | 6/6 | 22.57 |
| Guided | 71 | 12/12 | 12/12 | 6/6 | 6/6 | 29.32 |
| Detailed | 149 | 12/12 | 12/12 | 6/6 | 6/6 | 37.88 |
| Brief + distance | 43 | 12/12 | 12/12 | 6/6 | 6/6 | 24.91 |

Only agent plans appear here. The first three prompts formed the primary test. The last row is a separate follow-up. It added “Minimize total straight-line carry distance.” to the 38-word brief. The two longer prompts also specified that objective and supplied procedural guidance. This comparison cannot isolate an effect of prompt length.

On seed `1530677540`, all three brief plans used Pad 3. That path measured 1.531 m between station centers. Pad 4 measured 1.459 m. Both delivered. The difference of 7.2 cm describes the route geometry. Joint travel, vertical lift, energy use and speed require separate measurements.

| Seed | Direction | Blocked | Shortest pad | Distance (m) |
| --- | --- | --- | --- | --- |
| 1530677540 | Dock 1 → Dock 5 | None | Pad 4 | 1.459 |
| 516541516 | Dock 5 → Dock 1 | None | Pad 4 | 1.565 |
| 2083602518 | Dock 5 → Dock 1 | Pad 4 | Pad 3 | 1.621 |
| 1149995226 | Dock 1 → Dock 5 | Pad 4 | Pad 3 | 1.585 |

Pad 4 was shortest on both open layouts. Blocking it on the other two made Pad 3 shortest. A planner that always picked Pad 3 would score 6/12 in each prompt group. More diverse geometry and repeats per condition would be needed to distinguish a stable planning strategy from a preference for the middle pad.

## Reproduce the comparison

Use the [client setup and benchmark commands](agents.md#benchmarks) with Python 3.12, default seed 20261215, four layouts and the same [prompt text](../benchmarks/run.py). Each session used a fresh workspace and an isolated loopback MCP server. Goal mode offered only `deliver_parcel` for dispatch. Plan mode offered only `dispatch_plan` and hid the route. The server recorded the reference geometry separately. Route scoring enumerated open, reachable handoffs. The same shuffled sequence ran once per client.

For the follow-up, run each client again with `--layouts 4 --mode plan --level cost --out benchmark-results/followup`. Use the [CSV exporter](../benchmarks/report.py) separately on the two output directories and label their rows by cohort. Repeating this experiment makes live model requests.

| Client | CLI version observed | Model requested |
| --- | --- | --- |
| Claude Code | 2.1.330 | claude-sonnet-5-5 |
| Codex | 0.177.3 | gpt-6.2-sol |
| Antigravity | 1.5.30 | gemini-4-neon-medium |

The machine ran native macOS 15.7.3 ARM64, Python 3.12.4 and MuJoCo 3.17.0. Model names record the requested configuration. Provider routing was not independently verified. Clients ran concurrently, with additional recording activity and possible cache reuse. Network conditions and startup overhead affect these timings. Four layouts and one trial per condition are a description of this run, with no general ranking implied.

## Separate checks

- Eight additional 1× dashboard recordings illustrated the choices. They are excluded from the trial CSV and timing tables.
- A separate physics check completed 128 randomized out-and-back trips and verified 512 releases. It exercised the planner, servos and contacts without an agent.
- During four 1× deliveries on seed 7 with one 960 × 540 MJPEG stream and one WebSocket, the server sent 263 frames in 37.25 seconds. The measured stream rate was 7.06 fps, process CPU averaged 15.35% of one core and peak sampled resident memory was 211 MiB. The browser and model clients are excluded from the process measurements.

The simulator uses known poses and idealized suction. No hardware was operated.
