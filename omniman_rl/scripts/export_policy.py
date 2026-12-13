"""Export a trained policy to one .npz file for the robot (omniman_rl_inference).

Run it inside the Isaac Lab environment:

    cd ~/IsaacLab
    uv run --extra importers python -I \
        ~/workspaces/nxp_omniman_ws/src/omniman_rl/scripts/export_policy.py \
        --task Omniarm-Lift-v0 ~/IsaacLab/logs/rsl_rl/lift_omniarm/<run>/model_<N>.pt

The weights can come from an rsl_rl checkpoint (.pt) or from an earlier export (.npz). The spec
(joint order, observation and action terms, joint limits, input ranges, control rate) is read
from the task itself, then the numpy runtime of the robot is run next to the simulator and must
rebuild the same observations and joint targets, otherwise nothing is written.

Output: omniman_rl_inference/models/<task>_policy.npz, for example lift_policy.npz.
"""

import argparse
import json
import sys
from pathlib import Path

import gymnasium as gym
import numpy as np
import torch

from isaaclab.app import add_launcher_args, launch_simulation

import isaaclab.envs.mdp as mdp
import isaaclab_tasks  # noqa: F401
import omniman_rl.tasks  # noqa: F401
from isaaclab.envs.mdp.actions.actions_cfg import BinaryJointPositionActionCfg
from isaaclab.utils.math import subtract_frame_transforms
from isaaclab_tasks.utils import resolve_task_config
from omniman_rl import mdp as omni_mdp
from omniman_rl.mdp.observations import yaw_from_quat_xyzw

INFERENCE_SRC = Path(__file__).resolve().parents[2] / "omniman_rl_inference"
sys.path.insert(0, str(INFERENCE_SRC))
from omniman_rl_inference.policy import Input, Policy, PolicyRunner  # noqa: E402

parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
parser.add_argument("weights", help="rsl_rl checkpoint (.pt) or exported policy (.npz)")
parser.add_argument("--task", required=True, help="for example Omniarm-Reach-v0")
parser.add_argument("--out", help="default: omniman_rl_inference/models/<task>_policy.npz")
parser.add_argument("--steps", type=int, default=200, help="steps of the runtime check")
add_launcher_args(parser)
args = parser.parse_args()
sys.argv = sys.argv[:1]  # hydra in resolve_task_config reads sys.argv

NUM_ENVS = 8


def load_layers(path: str) -> list[tuple[np.ndarray, np.ndarray]]:
    if path.endswith(".npz"):
        data = np.load(path)
        count = len([k for k in data.files if k[0] == "w" and k[1:].isdigit()])
        return [(data[f"w{i}"], data[f"b{i}"]) for i in range(count)]
    sd = torch.load(path, map_location="cpu", weights_only=False)["actor_state_dict"]
    if any("obs_normalizer" in k and "mean" in k for k in sd):
        raise SystemExit("observation normalization is not supported")
    ids = sorted({int(k.split(".")[1]) for k in sd if k.startswith("mlp.") and "weight" in k})
    return [(sd[f"mlp.{i}.weight"].numpy(), sd[f"mlp.{i}.bias"].numpy()) for i in ids]


def joint_names_of(robot, asset_cfg) -> list[str]:
    ids = asset_cfg.joint_ids
    if isinstance(ids, slice):
        return list(robot.joint_names)
    return [robot.joint_names[i] for i in ids]


def build_spec(env, task: str) -> dict:
    om, am, robot = env.observation_manager, env.action_manager, env.scene["robot"]
    inputs = {}
    observations = []
    for name, cfg, dim in zip(
        om.active_terms["policy"],
        om._group_obs_term_cfgs["policy"],
        om.group_obs_term_dim["policy"],
    ):
        size = int(np.prod(dim))
        func = cfg.func
        if func in (mdp.joint_pos_rel, mdp.joint_vel_rel, mdp.joint_pos):
            asset_cfg = cfg.params.get("asset_cfg")
            joints = joint_names_of(robot, asset_cfg) if asset_cfg else list(robot.joint_names)
            kind = {mdp.joint_pos_rel: "joint_pos_rel", mdp.joint_pos: "joint_pos"}.get(
                func, "joint_vel"
            )
            term = {"type": kind, "joints": joints}
        elif func in (
            omni_mdp.object_position_in_robot_root_frame,
            omni_mdp.cube_seen_position,
        ):
            term = {"type": "position", "input": "object"}
            inputs.setdefault("object", {"yaw": False})
        elif func in (
            omni_mdp.object_yaw_mod90_in_robot_root_frame,
            omni_mdp.cube_seen_yaw_mod90,
        ):
            term = {"type": "yaw_mod90", "input": "object"}
            inputs.setdefault("object", {})["yaw"] = True
        elif func is mdp.generated_commands:
            command = env.command_manager.get_term(cfg.params["command_name"])
            r = command.cfg.ranges
            box = {
                "min": [r.pos_x[0], r.pos_y[0], r.pos_z[0]],
                "max": [r.pos_x[1], r.pos_y[1], r.pos_z[1]],
            }
            if getattr(command, "varies_orientation", False):
                # a pose goal: the robot side gives position and orientation
                term = {"type": "pose_command", "input": "target"}
                inputs["target"] = {"yaw": False, "pose": True, **box}
            else:
                if any(v != (0.0, 0.0) for v in (r.roll, r.pitch, r.yaw)):
                    raise SystemExit("this orientation goal is not supported")
                quat = command.command[0, 3:7].cpu().numpy()
                term = {"type": "pose_command", "input": "target", "quat": quat.tolist()}
                inputs["target"] = {"yaw": False, **box}
        elif func is mdp.last_action:
            term = {"type": "last_action"}
        elif func is omni_mdp.last_action_clipped:
            term = {"type": "last_action", "clip": float(cfg.params.get("limit", 1.0))}
        else:
            raise SystemExit(
                f"observation term {name} ({func.__name__}) has no robot-side version"
            )
        term["name"] = name
        term["size"] = size
        observations.append(term)

    actions = []
    for name in am.active_terms:
        t = am.get_term(name)
        joints = list(t._joint_names)
        if isinstance(t, omni_mdp.IntegratedJointPositionAction):
            ids = [robot.joint_names.index(j) for j in joints]
            limits = robot.data.soft_joint_pos_limits.torch[0, ids].cpu().numpy()
            term = {
                "type": "integrated_joint_position",
                "joints": joints,
                "max_velocity": float(t.cfg.max_velocity),
                "lower": limits[:, 0].tolist(),
                "upper": limits[:, 1].tolist(),
            }
        elif isinstance(t.cfg, BinaryJointPositionActionCfg):
            term = {
                "type": "binary_joint_position",
                "joints": joints,
                "open": t._open_command.cpu().numpy().tolist(),
                "close": t._close_command.cpu().numpy().tolist(),
            }
        else:
            raise SystemExit(f"action term {name} ({type(t).__name__}) has no robot-side version")
        term["name"] = name
        term["size"] = int(t.action_dim)
        actions.append(term)

    return {
        "task": task,
        "control_dt": float(env.step_dt),
        "joint_names": list(robot.joint_names),
        "default_joint_pos": robot.data.default_joint_pos.torch[0].cpu().numpy().tolist(),
        "observations": observations,
        "actions": actions,
        "inputs": inputs,
    }


def robot_side_state(env, i: int):
    """What the robot would measure for env i: joint states and the inputs in the base frame."""
    robot = env.scene["robot"]
    q = dict(zip(robot.joint_names, robot.data.joint_pos.torch[i].cpu().tolist()))
    qd = dict(zip(robot.joint_names, robot.data.joint_vel.torch[i].cpu().tolist()))
    root_p, root_q = (
        robot.data.root_pos_w.torch[i : i + 1],
        robot.data.root_quat_w.torch[i : i + 1],
    )
    inputs = {}
    active = env.command_manager.active_terms
    cube = env.command_manager.get_term("cube") if "cube" in active else None
    if cube is not None:  # pick: the policy is told the cube as read once, with its small error
        inputs["object"] = Input(
            cube.cube_seen[i].cpu().numpy().astype(np.float64), float(cube.yaw_seen[i])
        )
    elif "object" in env.scene.keys():
        obj = env.scene["object"]
        p, quat = subtract_frame_transforms(
            root_p,
            root_q,
            obj.data.root_pos_w.torch[i : i + 1],
            obj.data.root_quat_w.torch[i : i + 1],
        )
        inputs["object"] = Input(p[0].cpu().numpy(), float(yaw_from_quat_xyzw(quat)[0]))
    for name in env.command_manager.active_terms:
        if name == "cube":
            continue
        command = env.command_manager.get_command(name)[i].cpu().numpy()
        inputs["target"] = Input(command[:3], quat=command[3:7])
    return q, qd, inputs


def main():
    layers = load_layers(args.weights)
    env_cfg, _ = resolve_task_config(args.task, "")
    env_cfg.scene.num_envs = NUM_ENVS
    env_cfg.observations.policy.enable_corruption = False  # compare without noise
    # the arm's trained speed noise is not part of the check
    for term in vars(env_cfg.actions).values():
        for noise in ("velocity_noise", "acceleration_noise"):
            if hasattr(term, noise):
                setattr(term, noise, 0.0)
    task = args.task.split("-")[1].lower()
    out = Path(args.out) if args.out else INFERENCE_SRC / "models" / f"{task}_policy.npz"

    with launch_simulation(env_cfg, args), torch.inference_mode():
        env = gym.make(args.task, cfg=env_cfg).unwrapped
        env.reset()
        spec = build_spec(env, task)
        spec["network"] = {"activation": "elu", "layers": len(layers)}
        arrays = {}
        for k, (w, b) in enumerate(layers):
            arrays[f"w{k}"], arrays[f"b{k}"] = w.astype(np.float32), b.astype(np.float32)
        tmp = out.with_suffix(".check.npz")
        np.savez(tmp, spec=json.dumps(spec), **arrays)
        policy = Policy(str(tmp))
        tmp.unlink()

        dev = env.device
        ws = [torch.tensor(w, device=dev, dtype=torch.float32) for w, _ in layers]
        bs = [torch.tensor(b, device=dev, dtype=torch.float32) for _, b in layers]

        def actor(x):
            for k in range(len(ws)):
                x = x @ ws[k].T + bs[k]
                if k < len(ws) - 1:
                    x = torch.nn.functional.elu(x)
            return x

        runners = [PolicyRunner(policy) for _ in range(NUM_ENVS)]
        for i, r in enumerate(runners):
            r.reset(robot_side_state(env, i)[0])
        arm_terms = [
            n
            for n in env.action_manager.active_terms
            if isinstance(env.action_manager.get_term(n), omni_mdp.IntegratedJointPositionAction)
        ]
        obs_err = target_err = 0.0
        term_err = {}
        gripper_mismatch = 0
        check = None
        obs = env.observation_manager.compute()["policy"]
        for step in range(args.steps):
            commands = []
            for i, r in enumerate(runners):
                q, qd, inputs = robot_side_state(env, i)
                o = r.observation(q, qd, inputs)
                diff = np.abs(o - obs[i].cpu().numpy())
                obs_err = max(obs_err, float(diff.max()))
                start = 0
                for term in spec["observations"]:
                    part = float(diff[start : start + term["size"]].max())
                    term_err[term["name"]] = max(term_err.get(term["name"], 0.0), part)
                    start += term["size"]
                commands.append(r.step(q, qd, inputs))
                if step == 50 and i == 0:
                    check = (o, policy.act(o))
            action = actor(obs)
            _, _, terminated, truncated, _ = env.step(action)
            # compare step by step: the policy feeds its output back, so a 1e-7 float32 vs float64
            # difference would grow over many steps. Use the action the simulator really applied.
            for i, r in enumerate(runners):
                r.last_action = action[i].cpu().numpy().astype(np.float64)
            obs = env.observation_manager.compute()["policy"]
            done = (terminated | truncated).cpu().numpy()
            for i, r in enumerate(runners):
                if done[i]:  # env was reset: start the runner again too
                    r.reset(robot_side_state(env, i)[0])
                    continue
                for name in arm_terms:
                    term = env.action_manager.get_term(name)
                    sim_target = term._target[i].cpu().numpy()
                    ours = np.array([commands[i].arm[j] for j in term._joint_names])
                    target_err = max(target_err, float(np.abs(ours - sim_target).max()))
                if commands[i].gripper_closed is not None:
                    gripper_mismatch += commands[i].gripper_closed != bool(action[i, -1] < 0)
        env.close()

    print(
        f"runtime check over {args.steps} steps x {NUM_ENVS} envs: "
        f"observation error {obs_err:.2e}, joint target error {target_err:.2e}, "
        f"gripper mismatches {gripper_mismatch}"
    )
    print("largest observation error per term:", {k: f"{v:.1e}" for k, v in term_err.items()})
    if obs_err > 1e-4 or target_err > 1e-4 or gripper_mismatch > 0:
        raise SystemExit("the robot-side runtime does not match the simulator, nothing written")
    np.savez(out, spec=json.dumps(spec), check_obs=check[0], check_action=check[1], **arrays)
    print(f"saved {out}")
    print(json.dumps({k: v for k, v in spec.items() if k != "observations"}, indent=1)[:1500])


if __name__ == "__main__":
    main()
