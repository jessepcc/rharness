"""Run a single RoboDojo cell with local agent CLIs and a separate Isaac Sim venv."""

import argparse
import asyncio
import hashlib
import json
import os
import shutil
import signal
import sys
from contextlib import suppress
from datetime import UTC, datetime
from pathlib import Path
from urllib.parse import urlsplit
from uuid import uuid4

from benchmarks.clients import MODELS

from .server import FeedbackSession, Session
from .skills import POLICIES
from .summary import _episodes
from .wire import serve_policy


def _check(args: argparse.Namespace) -> Path:
    if args.agent == "agy" and args.effort != "medium":
        raise ValueError("Antigravity selects effort through its model identifier")
    if args.count < 1 or args.seed < 0 or not args.task.isidentifier():
        raise ValueError("Expected a positive count, nonnegative seed and a task name")
    if args.out.exists() and any(args.out.iterdir()):
        raise ValueError(f"Output directory must be new or empty: {args.out}")
    for name in ("deploy.py", "deploy.yml"):
        local = Path(__file__).with_name(name)
        target = args.dojo / "XPolicyLab/policy/rharness" / name
        if (
            not target.is_file()
            or hashlib.sha256(target.read_bytes()).digest()
            != hashlib.sha256(local.read_bytes()).digest()
        ):
            raise ValueError(f"Copy {local} to {target} before running")
    # The upstream shell script invokes both names. Keep venv symlinks intact.
    for name in ("python", "python3"):
        alias = args.sim_python.with_name(name)
        if not os.access(alias, os.X_OK) or not alias.samefile(args.sim_python):
            raise ValueError(f"Expected {alias} to reference {args.sim_python}")
    urdf = args.dojo / "Assets/Robots/x5/X5A.urdf"
    if not urdf.is_file():
        raise FileNotFoundError(urdf)
    return urdf


async def _simulate(args: argparse.Namespace, run_id: str, port: int) -> None:
    cmd = [
        "bash",
        "scripts/robodojo.sh",
        "client",
        "--task",
        args.task,
        "--policy-name",
        "rharness",
        "--policy-host",
        "127.0.0.1",
        "--policy-port",
        str(port),
        "--action-type",
        "joint",
        "--ckpt",
        args.policy,
        "--seed",
        str(args.seed),
        "--eval-num",
        "1" if args.frame_only else str(args.count),
    ]
    env = os.environ.copy()
    env.update(
        PATH=f"{args.sim_python.parent}:{env['PATH']}",
        PYTHONPATH=os.pathsep.join(
            filter(None, [str(args.dojo), str(args.dojo / "XPolicyLab"), env.get("PYTHONPATH")])
        ),
        MPLBACKEND="Agg",
        ROBODOJO_MAX_BASH_RETRIES="1",
        ROBODOJO_RUN_ID=run_id,
        RHARNESS_FRAME_ONLY="1" if args.frame_only else "0",
    )
    log = args.out / "driver/sim.log"
    with log.open("xb") as stream:
        proc = await asyncio.create_subprocess_exec(
            *cmd,
            cwd=args.dojo,
            env=env,
            start_new_session=True,
            stdout=stream,
            stderr=asyncio.subprocess.STDOUT,
            stdin=asyncio.subprocess.DEVNULL,
        )
        try:
            code = await proc.wait()
        finally:
            if proc.returncode is None:
                with suppress(ProcessLookupError):
                    os.killpg(proc.pid, signal.SIGTERM)
                with suppress(TimeoutError):
                    await asyncio.wait_for(proc.wait(), 8)
                # The shell may have exited before its Python/encoder descendants.
                with suppress(ProcessLookupError):
                    os.killpg(proc.pid, signal.SIGKILL)
                await proc.wait()
    if code:
        raise RuntimeError(f"Simulator exited with status {code}. See {log}")


async def run(args: argparse.Namespace) -> None:
    urdf = _check(args)
    trials = args.out / "driver/trials"
    trials.mkdir(parents=True)
    stamp = datetime.now(UTC).strftime("%Y%m%dT%H%M%SZ")
    run_id = f"{'smoke' if args.frame_only else 'run'}-{stamp}-{uuid4().hex}"
    source = (
        args.dojo
        / "eval_result/RoboDojo"
        / args.task
        / "rharness/arx_x5"
        / f"{args.seed}_ckpt_name={args.policy},action_type=joint"
        / run_id
    )
    if source.exists():
        raise FileExistsError(source)
    session_type = FeedbackSession if args.closed_loop else Session
    session = session_type(
        urdf, args.policy, trials, args.agent, model=args.model, effort=args.effort
    )
    original_path = sys.path.copy()
    sys.path[:0] = [str(args.dojo), str(args.dojo / "XPolicyLab")]
    try:
        async with serve_policy(session) as url:
            port = urlsplit(url).port
            assert port is not None
            await _simulate(args, run_id, port)
    finally:
        sys.path[:] = original_path
        await session.reset()
    if args.frame_only:
        # A zero-action return still creates an upstream result. Keep this
        # diagnostic out of the official latest-run aggregator.
        result = source / "_result.json"
        if result.exists():
            result.rename(source / "_frame_only.json")
        if (
            session.count
            or getattr(session, "frames", 0) != 1
            or len(list(trials.glob("*/obs.npz"))) != 1
        ):
            raise RuntimeError("Expected exactly one observation and no decisions")
        print(f"One observation verified in {trials}")
        return
    config = dict(
        key=args.out.name,
        task=args.task,
        agent=args.agent,
        model=args.model or MODELS[args.agent],
        effort=args.effort,
        policy=args.policy,
        count=args.count,
        seed=args.seed,
    )
    if args.closed_loop:
        config["mode"] = "closed-loop"
    shutil.copytree(source, args.out / "judge")
    _episodes(args.out, config)
    (args.out / "config.json").write_text(json.dumps(config, indent=2) + "\n")


async def _main(args: argparse.Namespace) -> None:
    task = asyncio.current_task()
    assert task is not None
    asyncio.get_running_loop().add_signal_handler(signal.SIGTERM, task.cancel)
    await run(args)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dojo", type=Path, required=True)
    parser.add_argument(
        "--sim-python", type=Path, required=True, help="Isaac Sim Python 3.11 in a separate venv"
    )
    parser.add_argument("--out", type=Path, required=True, help="New or empty experiment cell")
    parser.add_argument("--agent", choices=MODELS, required=True)
    parser.add_argument("--model", help="Override the pilot model for this client")
    parser.add_argument("--effort", choices=("medium", "max"), default="medium")
    parser.add_argument("--policy", choices=POLICIES, required=True)
    parser.add_argument("--task", required=True)
    parser.add_argument("--count", type=int, default=3)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument(
        "--closed-loop", action="store_true", help="Observe after every skill, no planning deadline"
    )
    parser.add_argument(
        "--frame-only", action="store_true", help="Check one camera observation without scoring"
    )
    args = parser.parse_args()
    args.dojo = args.dojo.absolute()
    args.sim_python = args.sim_python.absolute()
    try:
        asyncio.run(_main(args))
    except (OSError, ValueError, KeyError, RuntimeError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
