import gymnasium as gym

from . import agents

gym.register(
    id="Omniarm-Lift-v0",
    entry_point="isaaclab.envs:ManagerBasedRLEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.lift_env_cfg:OmniarmLiftEnvCfg",
        "rsl_rl_cfg_entry_point": f"{agents.__name__}.rsl_rl_ppo_cfg:OmniarmLiftPPORunnerCfg",
        "default_agent": "rsl_rl",
    },
)
