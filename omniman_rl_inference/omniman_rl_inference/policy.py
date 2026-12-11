"""Reach policy and controller logic, plain numpy (no ROS, no torch).

The network and every constant that the policy was trained with are stored together in one
.npz file, written by omniman_rl/scripts/export_reach_policy.py. This file must build the
observation exactly like the Isaac Lab task does:

    obs (25) = [ joint_pos - default_pos (6),
                 joint_vel (6),
                 target pose in base_link (7) = x y z qx qy qz qw,
                 last raw action (6) ]
"""

from __future__ import annotations

import numpy as np

IDENTITY_QUAT_XYZW = np.array([0.0, 0.0, 0.0, 1.0])


class ReachPolicy:
    """MLP actor: 25 -> 64 -> 64 -> 6 with ELU, deterministic (mean of the action distribution)."""

    def __init__(self, path: str):
        data = np.load(path, allow_pickle=False)
        self.weights = [data[f"w{i}"] for i in range(3)]
        self.biases = [data[f"b{i}"] for i in range(3)]
        self.joint_names = [str(n) for n in data["joint_names"]]
        self.default_q = data["default_q"].astype(float)
        self.lower = data["lower"].astype(float)
        self.upper = data["upper"].astype(float)
        self.target_min = data["target_min"].astype(float)
        self.target_max = data["target_max"].astype(float)
        self.max_velocity = float(data["max_velocity"])
        self.control_dt = float(data["control_dt"])
        self.obs_dim = self.weights[0].shape[1]

    def act(self, obs: np.ndarray) -> np.ndarray:
        x = np.asarray(obs, dtype=np.float64)
        for i, (w, b) in enumerate(zip(self.weights, self.biases)):
            x = w @ x + b
            if i < len(self.weights) - 1:
                x = np.where(x > 0.0, x, np.expm1(np.minimum(x, 0.0)))  # ELU
        return x


class ReachController:
    """Turns joint states and a target point into joint position targets, 30 Hz.

    The policy output is an action in [-1, 1] per joint. It moves a position target by
    action * max_velocity * dt, clamped to the joint limits. This is the same action term the
    policy was trained with (omniman_rl/mdp/actions.py), so the arm never gets a command faster
    than max_velocity.
    """

    def __init__(self, policy: ReachPolicy, velocity_scale: float = 1.0):
        self.policy = policy
        self.max_step = policy.max_velocity * velocity_scale * policy.control_dt
        self.target_q = policy.default_q.copy()
        self.last_action = np.zeros(len(policy.default_q))

    def reset(self, q: np.ndarray) -> None:
        """Start from the current joint positions with no previous action."""
        self.target_q = np.asarray(q, dtype=float).copy()
        self.last_action = np.zeros_like(self.target_q)

    def target_in_range(self, target_b: np.ndarray) -> bool:
        return bool(
            np.all(target_b >= self.policy.target_min)
            and np.all(target_b <= self.policy.target_max)
        )

    def observation(self, q: np.ndarray, qd: np.ndarray, target_b: np.ndarray) -> np.ndarray:
        return np.concatenate(
            [
                np.asarray(q, dtype=float) - self.policy.default_q,
                np.asarray(qd, dtype=float),
                np.asarray(target_b, dtype=float),
                IDENTITY_QUAT_XYZW,
                self.last_action,
            ]
        )

    def step(self, q: np.ndarray, qd: np.ndarray, target_b: np.ndarray) -> np.ndarray:
        """One control step. Returns the new joint position targets (6)."""
        action = self.policy.act(self.observation(q, qd, target_b))
        self.last_action = action  # the task feeds the raw action back, unclamped
        step = np.clip(action, -1.0, 1.0) * self.max_step
        self.target_q = np.clip(self.target_q + step, self.policy.lower, self.policy.upper)
        return self.target_q.copy()
