"""Shared synthetic samples. Importing these never collects or skips tests."""

import hashlib
import json

import numpy as np

PICK = {"op": "pick", "arm": "left", "u": 200, "v": 262, "z_mm": 40}
PLACE = PICK | {"op": "place", "u": 235, "z_mm": 25}
TAP = PICK | {"op": "tap", "arm": "right", "u": 440, "repeat": 2}
HOME = {"op": "home", "arm": "left"}


def observation():
    return {
        "state": {
            "left_arm_joint_state": [0.0] * 6,
            "right_arm_joint_state": [0.0] * 6,
            "left_ee_joint_state": [1.0],
            "right_ee_joint_state": [1.0],
        },
        "vision": {"cam_head": {"color": np.zeros((480, 640, 3), dtype=np.uint8)}},
    }


def write(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data))


def synthetic_cell(root, key="r1", agent="claude", layouts=(42, 8)):
    folder = root / key
    write(
        folder / "config.json",
        dict(key=key, task="press_by_number", agent=agent, policy="direct", seed=0, count=2),
    )
    write(
        folder / "judge/_result.json",
        dict(
            eval_time=2,
            success_rate=0.5,
            score=60,
            details={
                "1": dict(success=False, score=0.2, layout_id=layouts[1]),
                "0": dict(success=True, score=1, layout_id=layouts[0]),
            },
        ),
    )
    for order, token in enumerate(["zzz", "aaa"]):
        trial = folder / "driver/trials" / token
        decision = dict(
            order=order,
            agent=agent,
            model="test",
            effort="max",
            elapsed_s=10,
            digest=hashlib.sha256(token.encode()).hexdigest(),
        )
        if order:
            decision.update(calls=[], plan=[], error="timeout")
        else:
            decision.update(calls=["observe", "submit"], plan=[{"arm": "left", "op": "home"}])
            write(
                trial / "motion.json",
                dict(
                    policy="direct",
                    observations=1,
                    run=dict(status="running"),
                    motions=[dict(skill="home", robot="left", commands=24)],
                ),
            )
        write(trial / "agent.json", decision)
        (trial / "obs.npz").write_bytes(token.encode())
    return folder


def sample():
    obs = observation()
    pic = np.indices((480, 640))[1].astype(np.uint8)
    obs["vision"] = {
        k: {"color": np.stack([pic] * 3, axis=-1)}
        for k in ("cam_head", "cam_left_wrist", "cam_right_wrist")
    }
    return dict(
        obs,
        instruction="Use both arms.",
        extra_info={"detailed_instruction": "Test", "secret": "omitted"},
    )
