"""Launcher tests with a local shell fixture. No Isaac or live agent is invoked."""

import asyncio
import json
import shutil
import sys
from argparse import Namespace
from contextlib import asynccontextmanager
from pathlib import Path

import pytest

pytest.importorskip("scipy")
from benchmarks.dojo import run

from .fixtures import sample, synthetic_cell


@pytest.fixture
def args(tmp_path, monkeypatch):
    dojo = tmp_path / "RoboDojo"
    policy = dojo / "XPolicyLab/policy/rharness"
    policy.mkdir(parents=True)
    for name in ("deploy.py", "deploy.yml"):
        shutil.copyfile(Path(run.__file__).with_name(name), policy / name)
    urdf = dojo / "Assets/Robots/x5/X5A.urdf"
    urdf.parent.mkdir(parents=True)
    urdf.touch()
    (dojo / "scripts").mkdir()
    (dojo / "scripts/robodojo.sh").write_text(
        """set -eu
echo "$@"
echo "simulator stderr" >&2
test "$MPLBACKEND" = Agg
test "$ROBODOJO_MAX_BASH_RETRIES" = 1
test "$RHARNESS_FRAME_ONLY" = 0
test "$(command -v python)" = "$PWD/bin/python"
test -z "${OMNI_KIT_ACCEPT_EULA:-}"
target="eval_result/RoboDojo/press_by_number/rharness/arx_x5/2_ckpt_name=direct,action_type=joint/$ROBODOJO_RUN_ID"
mkdir -p "$target"
cp r1/judge/_result.json "$target/"
"""
    )
    (dojo / "bin").mkdir()
    for alias in ("python", "python3"):
        (dojo / "bin" / alias).symlink_to(sys.executable)
    source = synthetic_cell(dojo)
    monkeypatch.delenv("OMNI_KIT_ACCEPT_EULA", raising=False)
    monkeypatch.setenv("RHARNESS_FRAME_ONLY", "1")

    @asynccontextmanager
    async def serve(session):
        shutil.copytree(source / "driver/trials", session.out, dirs_exist_ok=True)
        yield "ws://127.0.0.1:31234"

    monkeypatch.setattr(run, "serve_policy", serve)
    return Namespace(
        dojo=dojo,
        out=tmp_path / "my cell",
        sim_python=dojo / "bin/python",
        task="press_by_number",
        policy="direct",
        agent="claude",
        model="test",
        effort="max",
        seed=2,
        count=2,
        frame_only=False,
        closed_loop=False,
    )


async def test_launch_and_publish_only_after_checks(args):
    args.out.mkdir()
    await run.run(args)
    log = (args.out / "driver/sim.log").read_text()
    assert (
        "client --task press_by_number --policy-name rharness --policy-host 127.0.0.1 "
        "--policy-port 31234 --action-type joint --ckpt direct --seed 2 --eval-num 2" in log
    )
    assert "simulator stderr" in log
    assert json.loads((args.out / "config.json").read_text()) == {
        "key": "my cell",
        "agent": "claude",
        "model": "test",
        "effort": "max",
        "task": "press_by_number",
        "seed": 2,
        "count": 2,
        "policy": "direct",
    }
    with pytest.raises(ValueError, match="empty"):
        await run.run(args)


async def test_incomplete_run_has_no_config(args):
    args.count = 3
    with pytest.raises(ValueError, match="incomplete"):
        await run.run(args)
    assert not (args.out / "config.json").exists()


@pytest.mark.parametrize("name", ["deploy.py", "deploy.yml"])
async def test_adapter_hash_mismatch_before_launch(args, name):
    (args.dojo / "XPolicyLab/policy/rharness" / name).write_text("old adapter")
    with pytest.raises(ValueError, match="Copy"):
        await run.run(args)
    assert not args.out.exists()


async def test_frame_only_is_never_scored(args, monkeypatch):

    @asynccontextmanager
    async def serve(session):
        session.observe(sample())
        yield "ws://127.0.0.1:31000"

    monkeypatch.setattr(run, "serve_policy", serve)
    script = args.dojo / "scripts/robodojo.sh"
    script.write_text(script.read_text().replace('FRAME_ONLY" = 0', 'FRAME_ONLY" = 1'))
    args.frame_only = True
    await run.run(args)
    assert "--eval-num 1" in (args.out / "driver/sim.log").read_text()
    assert len(list(args.out.rglob("obs.npz"))) == 1
    assert not (args.out / "config.json").exists()
    assert not (args.out / "judge").exists()
    assert not list((args.dojo / "eval_result").rglob("_result.json"))


async def test_cancel_stops_the_owned_subprocess(args, monkeypatch):
    (args.out / "driver").mkdir(parents=True)
    (args.dojo / "scripts/robodojo.sh").write_text("exec sleep 45\n")
    started = asyncio.get_running_loop().create_future()
    spawn = asyncio.create_subprocess_exec

    async def capture(*cmd, **opts):
        proc = await spawn(*cmd, **opts)
        started.set_result(proc)
        return proc

    monkeypatch.setattr(asyncio, "create_subprocess_exec", capture)
    task = asyncio.create_task(run._simulate(args, "fixture", 123))
    proc = await asyncio.wait_for(started, 5)
    task.cancel()
    with pytest.raises(asyncio.CancelledError):
        await task
    assert proc.returncode is not None
