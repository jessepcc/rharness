"""Bridge one live XPolicyLab session to a new rharness Fleet per episode."""

import argparse
import asyncio
import hashlib
import io
import json
from pathlib import Path
from uuid import uuid4

import numpy as np
from PIL import Image

from rharness.fleet import Fleet

from .skills import POLICIES, Driver, as_plan
from .wire import serve_policy

CAMERAS = ("cam_head", "cam_left_wrist", "cam_right_wrist")


def snapshot(obs):
    """Serialize RGB, published robot state and instructions only. Never use pickle."""
    data = {}
    for name in CAMERAS:
        frame = obs["vision"][name]["color"]
        if frame.shape != (480, 640, 3) or frame.dtype != np.uint8 or np.ptp(frame) < 10:
            raise ValueError(f"Missing or invalid camera {name}")
        data[name] = frame
    data["instruction"] = str(obs["instruction"])
    data["detail"] = str(obs.get("extra_info", {}).get("detailed_instruction", ""))
    data["state"] = json.dumps(
        {k: np.asarray(v).tolist() for k, v in obs["state"].items()}, allow_nan=False
    )
    f = io.BytesIO()
    np.savez_compressed(f, **data)
    return f.getvalue()


def load_obs(path):
    with np.load(path, allow_pickle=False) as a:
        return dict(
            vision={k: {"color": a[k]} for k in CAMERAS},
            state=json.loads(str(a["state"])),
            instruction=str(a["instruction"]),
            extra_info={"detailed_instruction": str(a["detail"])},
        )


class Session:
    def __init__(self, urdf, policy, out, agent, *, model=None, effort="medium"):
        self.urdf, self.policy, self.out, self.agent = urdf, policy, out, agent
        self.model, self.effort = model, effort
        self.fleet = None
        self.episode = None
        self.count = 0

    async def reset(self):
        if self.fleet:
            await self.fleet.close()
        self.episode = None
        self.fleet = None

    def observe(self, obs):
        if self.episode is None:
            root = self.out / uuid4().hex
            root.mkdir()
            (root / "obs.npz").write_bytes(snapshot(obs))
            Image.fromarray(obs["vision"]["cam_head"]["color"]).save(root / "start.png")
            self.episode = root
            self.frames = 0
            print("OBS", root.name, flush=True)
        self.frames += 1

    async def decision(self, obs):
        if self.agent != "exchange":
            from .agent import decide

            decision = await decide(self.agent, obs, model=self.model, effort=self.effort)
            decision["digest"] = hashlib.sha256((self.episode / "obs.npz").read_bytes()).hexdigest()
            decision["order"] = self.count
            self.count += 1
            return decision
        # A separate host may hold the CLI credentials. Replies are episode-local.
        path = self.episode / "decision.json"
        async with asyncio.timeout(110):
            while True:
                try:
                    return json.loads(path.read_text())
                except (FileNotFoundError, json.JSONDecodeError):
                    await asyncio.sleep(0.2)

    async def predict(self, obs):
        root = self.episode
        if not self.fleet:
            try:
                decision = await self.decision(obs)
            except TimeoutError:
                decision = {"error": "No agent decision before deadline", "plan": []}
            (root / "agent.json").write_text(json.dumps(decision, indent=2))
            if not decision["plan"]:
                return None
            self.driver = Driver(self.urdf, self.policy, obs)
            self.fleet = Fleet(self.driver, heartbeat_s=180)
            await self.fleet.start()
            try:
                self.run = self.fleet.dispatch(as_plan(decision["plan"]))
            except (ValueError, KeyError) as exc:
                (root / "rejected.txt").write_text(str(exc))
                return None
        self.driver.observe(obs)
        chunk = await self.driver.next_chunk(self.run)
        record = {
            "policy": self.policy,
            "observations": self.frames,
            "run": self.run.view(),
            "motions": self.driver.records,
            "events": list(self.fleet.events),
        }
        (root / "motion.json").write_text(json.dumps(record, indent=2))
        n = len(self.driver.records)
        print("STEP", root.name, n, self.frames, len(chunk or []), self.run.status, flush=True)
        if chunk:
            (root / f"chunk-{n:02}.json").write_text(json.dumps(chunk))
        return chunk


async def serve(args):
    args.out.mkdir(parents=True, exist_ok=False)
    session = Session(args.urdf, args.policy, args.out, args.agent)
    try:
        async with serve_policy(session, port=args.port) as url:
            print("READY", url, flush=True)
            await asyncio.Event().wait()
    finally:
        await session.reset()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--urdf", required=True, type=Path)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--port", type=int, default=19000)
    parser.add_argument("--policy", choices=POLICIES, required=True)
    parser.add_argument("--agent", choices=("codex", "claude", "agy", "exchange"), required=True)
    asyncio.run(serve(parser.parse_args()))
