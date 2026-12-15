import gymnasium as gym

from . import agents

gym.register(
    id="Omniarm-Place-v0",
    entry_point="isaaclab.envs:ManagerBasedRLEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.place_env_cfg:OmniarmPlaceEnvCfg",
        "rsl_rl_cfg_entry_point": f"{agents.__name__}.rsl_rl_ppo_cfg:OmniarmPlacePPORunnerCfg",
        "default_agent": "rsl_rl",
    },
)
