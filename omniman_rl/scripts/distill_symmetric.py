"""Make a left-right symmetric pick policy from one that works on one side only (DAgger).

Teacher: the policy as it is for a cube on the right (seen y <= 0), the policy mirrored for a cube
on the left (tasks/pick/agents/symmetry.py). The student (same network, starting from the policy's
weights) learns the teacher's action means and values on the states it visits itself. Writes an
rsl_rl checkpoint, to go on training with PICK_SYMMETRY=1 (pick v2 was made this way from a policy
that failed in the near-left corner of the table).

    cd ~/IsaacLab && PICK_RESUME=1 .venv/bin/python -I \
        <this script> <policy.pt> <out.pt>
"""
import argparse
import copy
import sys

import gymnasium as gym
import torch
from torch import nn

from isaaclab.app import add_launcher_args, launch_simulation

import isaaclab_tasks  # noqa: F401
import omniman_rl.tasks  # noqa: F401
from isaaclab_tasks.utils import resolve_task_config

TASK = "Omniarm-Pick-v0"
p = argparse.ArgumentParser()
p.add_argument("teacher")
p.add_argument("out")
p.add_argument("--num_envs", type=int, default=4096)
p.add_argument("--rounds", type=int, default=5)
p.add_argument("--steps", type=int, default=360)
p.add_argument("--epochs", type=int, default=4)
add_launcher_args(p)
args = p.parse_args()
sys.argv = sys.argv[:1]


def mlp(out):
    return nn.Sequential(
        nn.Linear(25, 256), nn.ELU(), nn.Linear(256, 128), nn.ELU(),
        nn.Linear(128, 64), nn.ELU(), nn.Linear(64, out),
    )


def load_mlp(sd, out, device):
    m = mlp(out).to(device)
    m.load_state_dict({k[4:]: v for k, v in sd.items() if k.startswith("mlp.")})
    return m


env_cfg, _ = resolve_task_config(TASK, "")
env_cfg.scene.num_envs = args.num_envs
with launch_simulation(env_cfg, args):
    env = gym.make(TASK, cfg=env_cfg)
    u = env.unwrapped
    dev = u.device
    from omniman_rl.tasks.pick.agents import symmetry as sym
    ck = torch.load(args.teacher, map_location=dev, weights_only=False)
    t_actor = load_mlp(ck["actor_state_dict"], 7, dev).eval()
    t_critic = load_mlp(ck["critic_state_dict"], 1, dev).eval()
    s_actor = load_mlp(ck["actor_state_dict"], 7, dev)
    s_critic = load_mlp(ck["critic_state_dict"], 1, dev)
    opt = torch.optim.Adam(list(s_actor.parameters()) + list(s_critic.parameters()), lr=3e-4)
    term = u.command_manager.get_term("cube")

    def teacher(o):
        s = sym._yaw_signs(env)
        mo = sym._mirror_obs(o, s)
        left = (o[:, 14] > 0).unsqueeze(1)
        a = torch.where(left, sym._mirror_actions(t_actor(mo), s), t_actor(o))
        v = torch.where(left, t_critic(mo), t_critic(o))
        return a, v

    data = []
    obs, _ = env.reset()
    for r in range(args.rounds):
        X, A, V = [], [], []
        held = torch.zeros(args.num_envs, device=dev)
        side = None
        alive = torch.ones(args.num_envs, dtype=torch.bool, device=dev)
        with torch.inference_mode():
            for t in range(args.steps):
                o = obs["policy"]
                if side is None:
                    side = o[:, 14].clone()
                ta, tv = teacher(o)
                X.append(o.clone())
                A.append(ta.clone())
                V.append(tv.clone())
                act = ta if r == 0 else s_actor(o)
                obs, *_ = env.step(act)
                held += (term.held() & alive).float()
                alive &= ~u.reset_buf.bool()
        ok = held >= 30
        lm, rm = side > 0.03, side < -0.03
        driver = "teacher" if r == 0 else "student"
        print(f"round {r} ({driver} drives): held>=1s left {ok[lm].float().mean():.0%}"
              f"  right {ok[rm].float().mean():.0%}  all {ok.float().mean():.0%}", flush=True)
        data.append((torch.cat(X).clone(), torch.cat(A).clone(), torch.cat(V).clone()))
        data = data[-3:]
        Xa = torch.cat([d[0] for d in data])
        Aa = torch.cat([d[1] for d in data])
        Va = torch.cat([d[2] for d in data])
        n = Xa.shape[0]
        for ep in range(args.epochs):
            perm = torch.randperm(n, device=dev)
            tot_a = tot_v = 0.0
            for i in range(0, n, 16384):
                idx = perm[i:i + 16384]
                la = ((s_actor(Xa[idx]) - Aa[idx]) ** 2).mean()
                lv = ((s_critic(Xa[idx]) - Va[idx]) ** 2).mean()
                opt.zero_grad()
                (la + 0.01 * lv).backward()
                opt.step()
                tot_a += la.item()
                tot_v += lv.item()
            nb = (n + 16383) // 16384
            print(f"   epoch {ep}: action mse {tot_a / nb:.5f}  value mse {tot_v / nb:.3f}",
                  flush=True)
        out = copy.deepcopy(ck)
        for k, v in s_actor.state_dict().items():
            out["actor_state_dict"]["mlp." + k] = v.detach().clone()
        for k, v in s_critic.state_dict().items():
            out["critic_state_dict"]["mlp." + k] = v.detach().clone()
        torch.save(out, args.out)
    print("saved", args.out)
