import gymnasium as gym

from . import agents

gym.register(
    id="Omniarm-Approach-v0",
    entry_point="isaaclab.envs:ManagerBasedRLEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.approach_env_cfg:OmniarmApproachEnvCfg",
        "rsl_rl_cfg_entry_point": f"{agents.__name__}.rsl_rl_ppo_cfg:OmniarmApproachPPORunnerCfg",
        "default_agent": "rsl_rl",
    },
)
