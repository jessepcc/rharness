"""Bridge one live XPolicyLab session to a new rharness Fleet per episode."""

import argparse
import asyncio
import hashlib
import io
import json
from pathlib import Path
from typing import Any
from uuid import uuid4

import numpy as np
from PIL import Image

from rharness.fleet import Fleet, Run

from .actions import Step, validate
from .skills import POLICIES, Driver, as_plan
from .wire import serve_policy

CAMERAS = ("cam_head", "cam_left_wrist", "cam_right_wrist")


def snapshot(obs: dict[str, Any], *, feedback: dict[str, Any] | None = None) -> bytes:
    """Serialize RGB, published robot state and instructions only. Never use pickle."""
    data: dict[str, Any] = {}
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
    if feedback is not None:
        data["feedback"] = json.dumps(feedback, allow_nan=False)
    buffer = io.BytesIO()
    np.savez_compressed(buffer, **data)
    return buffer.getvalue()


def load_obs(path: Path | io.BytesIO) -> dict[str, Any]:
    with np.load(path, allow_pickle=False) as archive:
        result: dict[str, Any] = dict(
            vision={k: {"color": archive[k]} for k in CAMERAS},
            state=json.loads(str(archive["state"])),
            instruction=str(archive["instruction"]),
            extra_info={"detailed_instruction": str(archive["detail"])},
        )
        if "feedback" in archive:
            result["feedback"] = json.loads(str(archive["feedback"]))
        return result


def publish(path: Path, data: bytes) -> None:
    """Readers must see either a complete packet or no packet."""
    pending = path.with_suffix(path.suffix + ".tmp")
    pending.write_bytes(data)
    pending.replace(path)


class Session:
    def __init__(
        self,
        urdf: Path,
        policy: str,
        out: Path,
        agent: str,
        *,
        model: str | None = None,
        effort: str = "medium",
    ) -> None:
        self.urdf, self.policy, self.out, self.agent = urdf, policy, out, agent
        self.model, self.effort = model, effort
        self.fleet: Fleet | None = None
        self.episode: Path | None = None
        self.count = 0

    async def reset(self) -> None:
        if self.fleet:
            await self.fleet.close()
        self.episode = None
        self.fleet = None

    def observe(self, obs: dict[str, Any]) -> None:
        if self.episode is None:
            root = self.out / uuid4().hex
            root.mkdir()
            (root / "obs.npz").write_bytes(snapshot(obs))
            Image.fromarray(obs["vision"]["cam_head"]["color"]).save(root / "start.png")
            self.episode = root
            self.frames = 0
            print("OBS", root.name, flush=True)
        self.frames += 1

    async def decision(self, obs: dict[str, Any]) -> dict[str, Any]:
        assert self.episode is not None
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

    async def predict(self, obs: dict[str, Any]) -> list[dict[str, Any]] | None:
        assert self.episode is not None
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
        self.record(chunk)
        return chunk

    def record(self, chunk: list[dict[str, Any]] | None) -> None:
        assert self.episode is not None and self.fleet is not None
        root = self.episode
        record = {
            "policy": self.policy,
            "observations": self.frames,
            "run": self.run.view(),
            "motions": self.driver.records,
            "events": list(self.fleet.events),
        }
        (root / "motion.json").write_text(json.dumps(record, indent=2))
        step_count = len(self.driver.records)
        print(
            "STEP",
            root.name,
            step_count,
            self.frames,
            len(chunk or []),
            self.run.status,
            flush=True,
        )
        if chunk:
            (root / f"chunk-{step_count:02}.json").write_text(json.dumps(chunk))


class FeedbackSession(Session):
    """Dispatch one action per camera revision. No clock runs against the planner."""

    closed_loop = True
    agent_task: asyncio.Task[dict[str, Any]] | None = None
    run: Run | None = None

    async def reset(self) -> None:
        if self.agent_task is not None:
            self.agent_task.cancel()
            await asyncio.gather(self.agent_task, return_exceptions=True)
            self.agent_task = None
        await super().reset()

    async def _start(self, obs: dict[str, Any]) -> None:
        assert self.episode is not None
        self.turns = self.episode / "turns"
        self.turns.mkdir()
        self.revision = 0
        self.run = None
        self.driver = Driver(self.urdf, self.policy, obs)
        self.fleet = Fleet(self.driver, heartbeat_s=180)
        await self.fleet.start()
        if self.agent != "exchange":
            from .feedback import Directory, play

            self.agent_task = asyncio.create_task(
                play(self.agent, Directory(self.turns), model=self.model, effort=self.effort)
            )

    async def _finish(self) -> None:
        assert self.episode is not None
        if self.agent_task is not None:
            result = await self.agent_task
            result["order"] = self.count
            result["digest"] = hashlib.sha256((self.episode / "obs.npz").read_bytes()).hexdigest()
            (self.episode / "agent.json").write_text(json.dumps(result, indent=2))
            self.agent_task = None
        self.count += 1

    def _publish(self, obs: dict[str, Any], terminal: bool) -> str:
        assert self.episode is not None
        feedback: dict[str, Any] = dict(
            revision=self.revision,
            commands=self.frames - 1,
            command_limit=obs.get("command_limit"),
            grippers_after_pick=sorted(self.driver.held),
            terminal=terminal,
        )
        if self.run is not None:
            job = self.run.jobs["s0"]
            feedback["last_motion"] = dict(status=job.status, message=job.message)
        packet = snapshot(obs, feedback=feedback)
        digest = hashlib.sha256(packet).hexdigest()
        publish(self.turns / f"{self.revision:02}.npz", packet)
        print("TURN", self.episode.name, self.revision, self.frames, terminal, flush=True)
        return digest

    async def _receive(self, digest: str) -> dict[str, Any] | None:
        path = self.turns / f"{self.revision:02}.json"
        while not path.exists():
            if self.agent_task is not None and self.agent_task.done():
                self.agent_task.result()
                raise RuntimeError("Agent stopped without closing its turn")
            await asyncio.sleep(0.1)
        reply = json.loads(path.read_text())
        if reply["revision"] != self.revision or reply["digest"] != digest:
            raise ValueError("Action does not match current observation")
        if reply["step"] is None:
            return None
        return validate([Step.model_validate(reply["step"])], self.driver.held)[0]

    async def _acknowledge(self, obs: dict[str, Any]) -> None:
        self.driver.observe(obs)
        if self.run is not None:
            if await self.driver.next_chunk(self.run) is not None:
                raise RuntimeError("Expected only one motion per decision")
            self.record(None)

    async def predict(self, obs: dict[str, Any]) -> list[dict[str, Any]] | None:
        if self.fleet is None:
            await self._start(obs)
        assert self.fleet is not None
        await self._acknowledge(obs)
        while True:
            terminal = self.revision >= 32 or bool(self.fleet.quarantine)
            digest = self._publish(obs, terminal)
            if terminal or (step := await self._receive(digest)) is None:
                await self._finish()
                return None
            self.revision += 1
            # The simulator has stayed paused during planning. Use the very frame
            # the agent saw for both robot registration and centered refinement.
            self.driver.observe(obs)
            self.driver.view = obs["vision"]["cam_head"]["color"]
            self.run = self.fleet.dispatch(as_plan([step]))
            chunk = await self.driver.next_chunk(self.run)
            self.record(chunk)
            if chunk:
                return chunk
            # IK rejected this target before motion. Return the error and unchanged scene.

    async def end_episode(self, obs: dict[str, Any]) -> None:
        await self._acknowledge(obs)
        self._publish(obs, True)
        await self._finish()


async def serve(args: argparse.Namespace) -> None:
    args.out.mkdir(parents=True, exist_ok=False)
    session_type = FeedbackSession if args.closed_loop else Session
    session = session_type(
        args.urdf,
        args.policy,
        args.out,
        args.agent,
        model=args.model,
        effort=args.effort,
    )
    try:
        async with serve_policy(session, port=args.port) as url:
            print("READY", url, flush=True)
            await asyncio.Event().wait()
    finally:
        await session.reset()


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--urdf", required=True, type=Path)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--port", type=int, default=19000)
    parser.add_argument("--policy", choices=POLICIES, required=True)
    parser.add_argument("--agent", choices=("codex", "claude", "agy", "exchange"), required=True)
    parser.add_argument("--model", help="Override the default model for this client")
    parser.add_argument("--effort", choices=("medium", "max"), default="medium")
    parser.add_argument("--closed-loop", action="store_true")
    return parser


def main() -> None:
    parser = build_parser()
    args = parser.parse_args()
    if args.agent == "agy" and args.effort != "medium":
        parser.error("Antigravity selects effort through its model identifier")
    if args.agent == "exchange" and (args.model is not None or args.effort != "medium"):
        parser.error("--model and --effort do not apply to --agent exchange")
    asyncio.run(serve(args))


if __name__ == "__main__":
    main()
