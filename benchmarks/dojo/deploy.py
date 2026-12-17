"""Install beside deploy.yml in XPolicyLab/policy/rharness. No simulator imports."""

import os

from XPolicyLab.utils.action_chunks import validate_action_chunk


def _poll(model_client, terminal=False):
    while True:
        response = model_client.call(func_name="poll_action", obs=terminal)
        if not response["pending"]:
            return response["actions"]


def eval_one_episode(TASK_ENV, model_client):
    """Use the official single-env loop with explicit early stopping and a frame check."""
    settings = model_client.call(func_name="reset") or {}
    feedback = settings.get("closed_loop", False)

    def observe():
        obs = TASK_ENV.get_obs()
        if feedback:
            obs["command_limit"] = int(TASK_ENV.step_lim)
        model_client.call(func_name="update_obs", obs=obs)

    while not TASK_ENV.is_episode_end():
        observe()
        if os.environ.get("RHARNESS_FRAME_ONLY") == "1":
            return
        actions = _poll(model_client) if feedback else model_client.call(func_name="get_action")
        if actions is None:
            return  # No more commands. The simulator performs its terminal check.
        validate_action_chunk(actions, TASK_ENV)
        for i, action in enumerate(actions):
            TASK_ENV.take_action(action)
            if TASK_ENV.is_episode_end() or i + 1 == len(actions):
                break
            observe()
    if feedback:
        observe()
        _poll(model_client, terminal=True)
