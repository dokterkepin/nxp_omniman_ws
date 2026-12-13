import gymnasium as gym

from . import agents

gym.register(
    id="Omniarm-Pick-v0",
    entry_point="isaaclab.envs:ManagerBasedRLEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.pick_env_cfg:OmniarmPickEnvCfg",
        "rsl_rl_cfg_entry_point": f"{agents.__name__}.rsl_rl_ppo_cfg:OmniarmPickPPORunnerCfg",
        "default_agent": "rsl_rl",
    },
)
