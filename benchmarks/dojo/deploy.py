"""Install beside deploy.yml in XPolicyLab/policy/rharness. No simulator imports."""

import os

from XPolicyLab.utils.action_chunks import validate_action_chunk


def eval_one_episode(TASK_ENV, model_client):
    """Use the official single-env loop with explicit early stopping and a frame check."""
    model_client.call(func_name="reset")
    while not TASK_ENV.is_episode_end():
        model_client.call(func_name="update_obs", obs=TASK_ENV.get_obs())
        if os.environ.get("RHARNESS_FRAME_ONLY") == "1":
            return
        actions = model_client.call(func_name="get_action")
        if actions is None:
            return  # No more commands. The simulator performs its terminal check.
        validate_action_chunk(actions, TASK_ENV)
        for i, action in enumerate(actions):
            TASK_ENV.take_action(action)
            if TASK_ENV.is_episode_end() or i + 1 == len(actions):
                break
            model_client.call(func_name="update_obs", obs=TASK_ENV.get_obs())
