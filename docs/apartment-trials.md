# Apartment mixed-robot trials

On 19 December 2026, four isolated loopback trials ran [benchmarks/apartment.py](../benchmarks/apartment.py) at `8×` simulation speed (`--timeout 180`) against `SimBackend` (`arm_01` + `vacuum_01`) with only MCP exposed. Machine-readable rows are in [apartment-trials.csv](apartment-trials.csv).

## Results

| Agent | Model | Condition | Complete | Parallel overlap | Partial preserved | Validated | Observed | Runs | Calls | Elapsed (s) | Exit |
| --- | --- | --- | --- | --- | --- | --- | --- | ---: | ---: | ---: | --- |
| `codex` | `gpt-6.2-sol` | nominal | True | True | — | True | True | 1 | 5 | 20.973 | 0 |
| `codex` | `gpt-6.2-sol` | fault | True | True | True | True | True | 2 | 10 | 34.101 | 0 |
| `claude` | `claude-sonnet-5-5` | nominal | False | False | — | False | False | 0 | 0 | 180.019 | timeout |
| `claude` | `claude-sonnet-5-5` | fault | False | False | False | False | False | 0 | 0 | 180.026 | timeout |

## Observations

- **`codex` nominal (`0a39c316b4c24538`):** Called `list_robots`, `get_world_state`, `validate_plan`, `dispatch_plan`, `wait_for_event`. Ran `sort_blocks` (`arm_01`) and `vacuum_room(living_room)` (`vacuum_01`) concurrently, then `vacuum_room(desk)`. All 3 blocks ended sorted, both rooms reached `0` debris, and all locks cleared.
- **`codex` fault (`f4fdcf8f7e2d45ec` → `9ff055e4668b421e`):** After `arm_01` failed mid-sort, `vacuum_room(living_room)` succeeded in parallel while `vacuum_room(desk)` was marked `blocked`. `codex` inspected `get_world_state`, validated a recovery plan containing only `retry_sort_desk` → `vacuum_desk`, dispatched the second run, waited for completion, and finished with all blocks sorted, `0` debris in both rooms, and no locks or quarantine.
- **`claude` nominal and fault:** The Claude Code CLI could not reach the model API. It logged `API error · retrying` until the 180 s timeout and made no MCP calls. These two rows record a connection failure and say nothing about the model.

## Reproduce

```sh
.venv/bin/python -m benchmarks.apartment codex --speed 8 --timeout 180 --out benchmark-results/codex-nominal
.venv/bin/python -m benchmarks.apartment codex --speed 8 --timeout 180 --fault --out benchmark-results/codex-fault
.venv/bin/python -m benchmarks.apartment claude --speed 8 --timeout 180 --out benchmark-results/claude-nominal
.venv/bin/python -m benchmarks.apartment claude --speed 8 --timeout 180 --fault --out benchmark-results/claude-fault
```

Limits: one run per cell, and only `codex` reached the robots, so this is not a cross-client comparison. The apartment is [kinematic](simulation.md#apartment): `Complete` confirms that the scripted motions reached their targets, not that grasps or contacts would hold.
