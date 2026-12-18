"""Protocol checks with synthetic observations. No simulator score is produced."""

import asyncio

import numpy as np
import pytest

from benchmarks.dojo.wire import _Model, serve_policy


def observation() -> dict:
    return {
        "state": {"left_arm_joint_state": [0.2, 0.4]},
        "vision": {"cam_head": {"color": np.zeros((2, 2, 3), dtype=np.uint8)}},
    }


class Hold:
    def __init__(self):
        self.frames = []
        self.calls = []

    async def reset(self):
        self.frames.clear()
        self.calls.clear()

    def observe(self, obs):
        self.frames.append(obs)

    def predict(self, obs):
        self.calls.append(obs)
        return [obs["state"], obs["state"]]


async def test_observations_are_consumed_once_and_cleared_on_reset():
    model = _Model(Hold(), {"left_arm_joint_state": 2})
    with pytest.raises(ValueError, match="Reset"):
        await model.update_obs(observation())
    await model.reset()
    obs = observation()
    await model.update_obs(obs)
    assert await model.get_action() == [obs["state"]] * 2
    with pytest.raises(ValueError, match="fresh"):
        await model.get_action()
    await model.update_obs(obs)
    await model.reset()
    with pytest.raises(ValueError, match="fresh"):
        await model.get_action()


@pytest.mark.parametrize(
    "bad",
    [
        {"env_idx": 1},
        {"vision": {}},
        {"vision": {"cam_head": {"color": np.zeros((8, 8), dtype=np.uint8)}}},
        {"state": {"left_arm_joint_state": [np.nan, 1]}},
    ],
)
async def test_bad_observation_invalidates_the_previous_frame(bad):
    model = _Model(Hold(), {"left_arm_joint_state": 2})
    await model.reset()
    await model.update_obs(observation())
    with pytest.raises(ValueError):
        await model.update_obs(observation() | bad)
    with pytest.raises(ValueError, match="fresh"):
        await model.get_action()


@pytest.mark.parametrize(
    "step",
    [
        {},
        {"left_ee_pose": np.zeros(7)},
        {"left_ee_pose": np.ones(6)},
        {"left_ee_pose": [np.inf] * 7},
        {"left_ee_pose": np.ones(7), "extra": []},
    ],
)
async def test_rejects_entire_chunk_when_a_later_step_is_invalid(step):
    class BadChunk(Hold):
        async def predict(self, obs):
            return [obs["state"], step]

    model = _Model(BadChunk(), {"left_ee_pose": 7})
    await model.reset()
    await model.update_obs(observation() | {"state": {"left_ee_pose": np.ones(7)}})
    with pytest.raises(ValueError):
        await model.get_action()


@pytest.mark.parametrize("action_type", ["joint", "ee"])
async def test_xpolicylab_websocket_and_deploy_loop(action_type):
    pytest.importorskip("client_server", reason="Requires the pinned XPolicyLab checkout")
    from client_server.ws.model_client import WsModelClient
    from XPolicyLab.policy.demo_policy.deploy import eval_one_episode
    from XPolicyLab.utils.process_data import (
        encode_image_bit,
        get_robot_action_dim_info,
        get_robot_state_schema,
    )

    class Env:
        robot_action_dim_info = get_robot_action_dim_info("arx_x5")
        deploy_cfg = {"action_type": action_type}

        def __init__(self):
            self.steps = []

        def get_obs(self):
            schema = get_robot_state_schema(action_type, self.robot_action_dim_info)
            rgb = np.full((16, 24, 3), [245, 10, 30], dtype=np.uint8)
            return {
                "state": {k: np.ones(n, dtype=np.float32) for k, n in schema.items()},
                "vision": {"cam_head": {"color": encode_image_bit(rgb) if self.steps else rgb}},
                "instruction": "Hold position",
                "env_idx": 0,
                "index": len(self.steps),
            }

        def take_action(self, action):
            self.steps.append(action)

        def is_episode_end(self):
            return len(self.steps) >= 3

    env, policy = Env(), Hold()

    def run(url):
        with WsModelClient(
            url=url,
            evaluation_id="transport",
            trial_id="trial",
            max_connect_attempts=1,
            request_timeout_s=5,
            handshake_timeout_s=5,
        ) as client:
            client.call("reset")
            eval_one_episode(env, client)

    async with serve_policy(policy, action_type=action_type) as url:
        await asyncio.to_thread(run, url)
    assert [obs["index"] for obs in policy.frames] == [0, 1, 2]
    assert [obs["index"] for obs in policy.calls] == [0, 2]
    assert len(env.steps) == 3
    for obs in policy.frames:
        rgb = obs["vision"]["cam_head"]["color"]
        assert rgb.shape == (16, 24, 3)
        assert rgb[0, 0, 0] > 240 and rgb[0, 0, 2] < 40
