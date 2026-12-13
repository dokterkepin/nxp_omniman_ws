"""Run any policy exported by omniman_rl/scripts/export_policy.py, plain numpy (no ROS, no torch).

The exported .npz holds the network (w0, b0, w1, b1, ...) and a JSON spec that says, in training
order, which observation terms the policy reads and which action terms it writes:

    observation terms                    action terms
    joint_pos_rel  q - default_q         integrated_joint_position  target += clip(a) * vmax * dt
    joint_pos      q (a finger)
    joint_vel      qd                    binary_joint_position      a < 0 -> close, else open
    position       x y z of an input
    yaw_mod90      sin/cos(4 yaw) of an input
    pose_command   x y z of an input + its quaternion (fixed, or given with the input)
    last_action    network output of the previous step, optionally clipped

Inputs are the points the robot side provides, by name (for example "target" and "object"), in
the base frame. A new task with the same kinds of terms needs no code change here.
"""

from __future__ import annotations

import json
from dataclasses import dataclass, field

import numpy as np


@dataclass
class Input:
    """A point given to the policy, in the base frame. yaw is only needed by yaw_mod90 terms,
    quat (x, y, z, w) only by pose_command terms whose goal orientation changes."""

    position: np.ndarray
    yaw: float = 0.0
    quat: np.ndarray | None = None


@dataclass
class Command:
    """What one control step asks the robot to do."""

    arm: dict[str, float] = field(default_factory=dict)  # joint name -> position target
    gripper_closed: bool | None = None  # None if the policy has no gripper action


class Policy:
    """The exported network and its spec. Deterministic: the mean of the action distribution."""

    def __init__(self, path: str):
        data = np.load(path, allow_pickle=False)
        self.spec = json.loads(str(data["spec"]))
        layers = self.spec["network"]["layers"]
        self.weights = [data[f"w{i}"].astype(np.float64) for i in range(layers)]
        self.biases = [data[f"b{i}"].astype(np.float64) for i in range(layers)]
        if self.spec["network"]["activation"] != "elu":
            raise ValueError("only elu networks are supported")
        self.task = self.spec["task"]
        self.control_dt = float(self.spec["control_dt"])
        self.joint_names = list(self.spec["joint_names"])
        self.default_q = dict(zip(self.joint_names, self.spec["default_joint_pos"]))
        self.observations = self.spec["observations"]
        self.actions = self.spec["actions"]
        self.inputs = self.spec["inputs"]  # name -> {"min": [...], "max": [...], "yaw": bool}
        self.obs_dim = self.weights[0].shape[1]
        self.action_dim = self.weights[-1].shape[0]
        # the exporter stores a recorded observation and the network output for it
        if "check_obs" in data.files:
            out = self.act(data["check_obs"])
            if not np.allclose(out, data["check_action"], atol=1e-4):
                raise ValueError(f"{path}: network output does not match the exported check")

    def act(self, obs: np.ndarray) -> np.ndarray:
        x = np.asarray(obs, dtype=np.float64)
        for i, (w, b) in enumerate(zip(self.weights, self.biases)):
            x = w @ x + b
            if i < len(self.weights) - 1:
                x = np.where(x > 0.0, x, np.expm1(np.minimum(x, 0.0)))  # ELU
        return x

    def arm_joints(self) -> list[str]:
        """Joints of the integrated_joint_position actions, in action order."""
        return [
            j
            for a in self.actions
            if a["type"] == "integrated_joint_position"
            for j in a["joints"]
        ]

    def used_joints(self) -> list[str]:
        """Joints whose state the policy needs: observed or commanded."""
        joints = [j for t in self.observations for j in t.get("joints", [])] + self.arm_joints()
        return list(dict.fromkeys(joints))

    def start_pose(self) -> dict[str, float]:
        """Arm pose the training episodes started from."""
        return {j: self.default_q[j] for j in self.arm_joints()}


class PolicyRunner:
    """Builds the observation exactly like the Isaac Lab task and turns actions into commands.

    velocity_scale lowers the maximum joint speed of integrated_joint_position actions. Call
    reset() with the current joint positions before the first step.
    """

    def __init__(self, policy: Policy, velocity_scale: float = 1.0):
        if not 0.0 < velocity_scale <= 1.0:
            raise ValueError("velocity_scale must be in (0, 1]")
        self.policy = policy
        self.velocity_scale = velocity_scale
        self.last_action = np.zeros(policy.action_dim)
        self.arm_target: dict[str, float] = {}

    def reset(self, q: dict[str, float]) -> None:
        """Start from the current joint positions, with no previous action."""
        self.last_action = np.zeros(self.policy.action_dim)
        self.arm_target = {j: float(q[j]) for j in self.policy.arm_joints()}

    def missing_inputs(self, inputs: dict[str, Input]) -> list[str]:
        return [name for name in self.policy.inputs if name not in inputs]

    def observation(
        self, q: dict[str, float], qd: dict[str, float], inputs: dict[str, Input]
    ) -> np.ndarray:
        parts = []
        for term in self.policy.observations:
            kind = term["type"]
            if kind == "joint_pos_rel":
                parts.append([q[j] - self.policy.default_q[j] for j in term["joints"]])
            elif kind == "joint_pos":
                parts.append([q[j] for j in term["joints"]])
            elif kind == "joint_vel":
                parts.append([qd[j] for j in term["joints"]])
            elif kind == "position":
                parts.append(inputs[term["input"]].position)
            elif kind == "yaw_mod90":
                yaw = inputs[term["input"]].yaw
                parts.append([np.sin(4.0 * yaw), np.cos(4.0 * yaw)])
            elif kind == "pose_command":
                goal = inputs[term["input"]]
                quat = goal.quat if goal.quat is not None else term["quat"]
                parts.append(np.concatenate([goal.position, quat]))
            elif kind == "last_action":
                clip = term.get("clip")
                parts.append(
                    self.last_action if clip is None else np.clip(self.last_action, -clip, clip)
                )
            else:
                raise ValueError(f"unknown observation term type {kind}")
        obs = np.concatenate([np.asarray(p, dtype=np.float64) for p in parts])
        if obs.shape[0] != self.policy.obs_dim:
            raise ValueError(
                f"observation has {obs.shape[0]} values, policy needs {self.policy.obs_dim}"
            )
        return obs

    def step(self, q: dict[str, float], qd: dict[str, float], inputs: dict[str, Input]) -> Command:
        """One control step from joint states and inputs."""
        action = self.policy.act(self.observation(q, qd, inputs))
        self.last_action = action  # the task feeds the raw action back, unclamped
        command = Command()
        start = 0
        for term in self.policy.actions:
            a = action[start : start + term["size"]]
            start += term["size"]
            if term["type"] == "integrated_joint_position":
                max_step = term["max_velocity"] * self.velocity_scale * self.policy.control_dt
                for i, joint in enumerate(term["joints"]):
                    target = self.arm_target[joint] + float(np.clip(a[i], -1.0, 1.0)) * max_step
                    target = min(max(target, term["lower"][i]), term["upper"][i])
                    self.arm_target[joint] = target
                    command.arm[joint] = target
            elif term["type"] == "binary_joint_position":
                command.gripper_closed = bool(a[0] < 0.0)
            else:
                raise ValueError(f"unknown action term type {term['type']}")
        return command
