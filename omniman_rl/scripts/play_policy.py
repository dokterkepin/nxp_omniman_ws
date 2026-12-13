"""Play an exported policy (.npz from export_policy.py) in the Isaac Lab viewer.

    cd ~/IsaacLab
    uv run --extra importers python -I \
        ~/workspaces/nxp_omniman_ws/src/omniman_rl/scripts/play_policy.py \
        --task Omniarm-Reach-v0 \
        ~/workspaces/nxp_omniman_ws/src/omniman_rl_inference/models/reach_policy.npz \
        --visualizer newton

It runs the same numpy code as the robot (omniman_rl_inference/policy.py), so what you see is what
the real arm gets. Run it on the PC with the monitor. Close the window or press Ctrl+C to stop.
"""

import argparse
import sys
from pathlib import Path

import gymnasium as gym
import torch

from isaaclab.app import add_launcher_args, launch_simulation

import isaaclab_tasks  # noqa: F401
import omniman_rl.tasks  # noqa: F401
from isaaclab.utils.math import subtract_frame_transforms
from isaaclab_tasks.utils import resolve_task_config
from omniman_rl.mdp.observations import yaw_from_quat_xyzw

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "omniman_rl_inference"))
from omniman_rl_inference.policy import Input, Policy, PolicyRunner  # noqa: E402

parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
parser.add_argument("policy", help="exported policy, for example reach_policy.npz")
parser.add_argument(
    "--task", required=True, help="Omniarm-Reach-v0, Omniarm-Lift-v0 or Omniarm-Approach-v0"
)
parser.add_argument("--num_envs", type=int, default=16)
add_launcher_args(parser)
args = parser.parse_args()
sys.argv = sys.argv[:1]  # hydra in resolve_task_config reads sys.argv


def robot_side_state(env, i):
    """What the robot would measure for env i: joint states and the inputs in the base frame."""
    robot = env.scene["robot"]
    q = dict(zip(robot.joint_names, robot.data.joint_pos.torch[i].cpu().tolist()))
    qd = dict(zip(robot.joint_names, robot.data.joint_vel.torch[i].cpu().tolist()))
    root_p, root_q = (
        robot.data.root_pos_w.torch[i : i + 1],
        robot.data.root_quat_w.torch[i : i + 1],
    )
    inputs = {}
    if "object" in env.scene.keys():
        obj = env.scene["object"]
        p, quat = subtract_frame_transforms(
            root_p,
            root_q,
            obj.data.root_pos_w.torch[i : i + 1],
            obj.data.root_quat_w.torch[i : i + 1],
        )
        inputs["object"] = Input(p[0].cpu().numpy(), float(yaw_from_quat_xyzw(quat)[0]))
    for name in env.command_manager.active_terms:
        command = env.command_manager.get_command(name)[i].cpu().numpy()
        if len(command) >= 7:  # a pose goal: position and orientation
            inputs["target"] = Input(command[:3], quat=command[3:7])
        else:
            inputs["target"] = Input(command[:3])
    return q, qd, inputs


def main():
    policy = Policy(args.policy)
    env_cfg, _ = resolve_task_config(args.task, "")
    env_cfg.scene.num_envs = args.num_envs
    if hasattr(env_cfg, "set_viewer_num_envs"):
        env_cfg.set_viewer_num_envs(args.num_envs)  # camera next to the robots that exist
    env_cfg.observations.policy.enable_corruption = False
    with launch_simulation(env_cfg, args), torch.inference_mode():
        env = gym.make(args.task, cfg=env_cfg).unwrapped
        env.reset()
        runners = [PolicyRunner(policy) for _ in range(args.num_envs)]
        for i, r in enumerate(runners):
            r.reset(robot_side_state(env, i)[0])
        action = torch.zeros(args.num_envs, policy.action_dim, device=env.device)
        print("Playing, close the window or press Ctrl+C to stop.")
        while True:
            for i, r in enumerate(runners):
                q, qd, inputs = robot_side_state(env, i)
                a = policy.act(r.observation(q, qd, inputs))
                r.last_action = a  # the task feeds the raw action back
                action[i] = torch.tensor(a, dtype=torch.float32, device=env.device)
            _, _, terminated, truncated, _ = env.step(action)
            for i in torch.nonzero(terminated | truncated).flatten().tolist():
                runners[i].reset(robot_side_state(env, i)[0])


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
