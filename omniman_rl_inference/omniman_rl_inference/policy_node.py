"""ROS 2 node that runs any exported policy (reach, lift, ...) on the real arm.

    /joint_states ─────────┐
    ~/<input> per input    ├─► policy @ 30 Hz ─► arm:     /arm_group_position_controller/commands
      (target, object)     ┘                     gripper: /gripper_controller/gripper_cmd (action)

What the policy reads and writes comes from the .npz (see policy.py), so the same node runs every
task. An input that needs a yaw (the lift task's cube) is a PoseStamped, the others are a
PointStamped. Inputs in another frame are converted to base_frame with TF.

Joints that exist only in simulation are mapped to real joints with joint_aliases, for example
"right_finger_prismatic_joint=gripper_prismatic_joint*-1" (the right finger mirrors the gripper).

Safety:
  * does nothing until ~/enable is called with true; false stops it, the arm holds its position.
  * joint states older than joint_state_timeout, or inputs listed in fresh_inputs that are older
    than input_timeout, stop the output.
  * joint speed is limited by the policy action (1 rad/s), velocity_scale lowers it further.
  * move_to_start: on enable, first move the arm to the pose the training started from, slowly
    in joint space, then start the policy (the lift policy was trained only near that pose).

~/state (std_msgs/String) reports: disabled, moving_to_start, waiting_for_inputs, running,
stale_joint_states, stale_inputs.
"""

from __future__ import annotations

import math

import numpy as np
import rclpy
import tf2_geometry_msgs  # noqa: F401  (registers PointStamped/PoseStamped for tf2)
from control_msgs.action import GripperCommand
from geometry_msgs.msg import PointStamped, PoseStamped
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String
from std_srvs.srv import SetBool
from tf2_ros import Buffer, TransformListener

from .policy import Input, Policy, PolicyRunner

START_TOLERANCE = 0.03  # rad, start pose reached (the real joints sag a little)
START_SPEED = 0.3  # rad/s, joint speed while moving to the start pose (times velocity_scale)


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def parse_aliases(entries: list[str]) -> dict[str, tuple[str, float]]:
    """["sim_joint=real_joint*-1", ...] -> {sim_joint: (real_joint, -1.0)}"""
    aliases = {}
    for entry in entries:
        if not entry:
            continue
        sim, real = entry.split("=")
        real, _, factor = real.partition("*")
        aliases[sim.strip()] = (real.strip(), float(factor) if factor else 1.0)
    return aliases


class PolicyNode(Node):
    def __init__(self):
        super().__init__("policy")
        p = self.declare_parameter
        p("policy_path", "")
        p("joint_states_topic", "/joint_states")
        p("arm_command_topic", "/arm_group_position_controller/commands")
        p("arm_command_joints", [""])  # joint order of the arm controller
        p("gripper_action", "/gripper_controller/gripper_cmd")
        p("gripper_joint", "gripper_prismatic_joint")
        p("gripper_max_effort", 1.0)
        p(
            "gripper_min_interval", 0.3
        )  # s between gripper changes, the gripper is slower than 30 Hz
        # safety: stop by itself when the arm does not follow or the gripper keeps flipping
        # optional safety stops, 0 = off (the default): no limit on the policy
        p("max_tracking_error", 0.0)  # rad between the command and the measured joint
        p("max_gripper_flips", 0)  # changes within gripper_flip_window
        p("gripper_flip_window", 8.0)  # s
        p("joint_aliases", [""])
        p("base_frame", "base_link")
        p("velocity_scale", 1.0)
        p("joint_state_timeout", 0.2)
        p("fresh_inputs", [""])  # inputs that must keep coming (a tracked object)
        p("input_timeout", 0.5)
        p("move_to_start", False)

        def param(name):
            return self.get_parameter(name).value

        path = param("policy_path")
        if not path:
            raise RuntimeError("policy_path is empty")
        self.policy = Policy(path)
        self.runner = PolicyRunner(self.policy, velocity_scale=float(param("velocity_scale")))
        self.aliases = parse_aliases(param("joint_aliases"))
        self.base_frame = param("base_frame")
        self.joint_timeout = float(param("joint_state_timeout"))
        self.input_timeout = float(param("input_timeout"))
        self.fresh_inputs = [n for n in param("fresh_inputs") if n in self.policy.inputs]
        self.move_to_start = bool(param("move_to_start"))
        self.arm_joints = [j for j in param("arm_command_joints") if j]
        missing = set(self.policy.arm_joints()) - set(self.arm_joints)
        if missing:
            raise RuntimeError(f"arm_command_joints lacks policy joints {sorted(missing)}")
        self.gripper_joint = param("gripper_joint")
        self.gripper_effort = float(param("gripper_max_effort"))
        self.gripper_interval = float(param("gripper_min_interval"))
        self.gripper_stamp = None  # time of the last gripper command
        self.max_tracking_error = float(param("max_tracking_error"))
        self.max_flips = int(param("max_gripper_flips"))
        self.flip_window = float(param("gripper_flip_window"))
        self.flip_times: list[Time] = []
        self.last_targets = None  # arm targets of the previous step
        self.gripper_positions = self._gripper_positions()

        self.q = self.qd = self.q_stamp = None
        self.inputs: dict[str, Input] = {}
        self.input_stamps: dict[str, Time] = {}
        self.state = "disabled"
        self.hold = None  # arm targets while moving to the start pose
        self.gripper_closed = None  # last gripper command sent

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(JointState, param("joint_states_topic"), self._on_joints, 10)
        for name, info in self.policy.inputs.items():
            msg_type = PoseStamped if info.get("yaw") or info.get("pose") else PointStamped
            self.create_subscription(
                msg_type, f"~/{name}", lambda m, n=name: self._on_input(n, m), 10
            )
        self.create_service(SetBool, "~/enable", self._on_enable)
        self.arm_pub = self.create_publisher(Float64MultiArray, param("arm_command_topic"), 10)
        self.state_pub = self.create_publisher(String, "~/state", 10)
        self.gripper_client = None
        if self.gripper_positions:
            self.gripper_client = ActionClient(self, GripperCommand, param("gripper_action"))
        self.create_timer(self.policy.control_dt, self._on_timer)

        inputs = ", ".join(
            f"~/{n} ({'PoseStamped' if i.get('yaw') or i.get('pose') else 'PointStamped'})"
            for n, i in self.policy.inputs.items()
        )
        self.get_logger().info(
            f"{self.policy.task} policy loaded ({self.policy.obs_dim} inputs, "
            f"{self.policy.action_dim} actions). Inputs: {inputs}. Call ~/enable to start."
        )

    # -- setup ----------------------------------------------------------------------------

    def _gripper_positions(self) -> dict[bool, float] | None:
        """Real gripper position for the policy's open and close commands, if it has a gripper."""
        for term in self.policy.actions:
            if term["type"] != "binary_joint_position":
                continue
            for i, joint in enumerate(term["joints"]):
                real, factor = self.aliases.get(joint, (joint, 1.0))
                if real == self.gripper_joint:
                    return {False: term["open"][i] * factor, True: term["close"][i] * factor}
            raise RuntimeError(f"no policy gripper joint maps to {self.gripper_joint}")
        return None

    # -- inputs ---------------------------------------------------------------------------

    def _on_joints(self, msg: JointState):
        index = {n: i for i, n in enumerate(msg.name)}
        q, qd = {}, {}
        try:
            for joint in self.policy.used_joints():
                real, factor = self.aliases.get(joint, (joint, 1.0))
                i = index[real]
                q[joint] = msg.position[i] * factor
                qd[joint] = (msg.velocity[i] if len(msg.velocity) > i else 0.0) * factor
        except KeyError as exc:
            self.get_logger().warn(f"joint_states has no {exc}", throttle_duration_sec=5.0)
            return
        self.q, self.qd = q, qd
        self.q_stamp = self.get_clock().now()

    def _on_input(self, name: str, msg):
        try:
            if msg.header.frame_id and msg.header.frame_id != self.base_frame:
                msg = self.tf_buffer.transform(msg, self.base_frame, timeout=Duration(seconds=0.2))
        except Exception as exc:  # tf2 raises several exception types
            self.get_logger().warn(
                f"cannot transform {name} to {self.base_frame}: {exc}", throttle_duration_sec=2.0
            )
            return
        if isinstance(msg, PoseStamped):
            p = msg.pose.position
            o = msg.pose.orientation
            value = Input(
                np.array([p.x, p.y, p.z]), yaw_of(o), np.array([o.x, o.y, o.z, o.w])
            )
        else:
            value = Input(np.array([msg.point.x, msg.point.y, msg.point.z]))
        info = self.policy.inputs[name]
        if name not in self.fresh_inputs:  # a goal: log it and warn when outside training
            self.get_logger().info(f"new {name} {np.round(value.position, 3).tolist()}")
            if "min" in info and not (
                np.all(value.position >= info["min"]) and np.all(value.position <= info["max"])
            ):
                self.get_logger().warn(
                    f"{name} is outside the trained range {info['min']} .. {info['max']}"
                )
        self.inputs[name] = value
        self.input_stamps[name] = self.get_clock().now()

    def _on_enable(self, request: SetBool.Request, response: SetBool.Response):
        if not request.data:
            self._set_state("disabled")
            response.success, response.message = True, "disabled, the arm holds its position"
            return response
        if not self._joints_fresh():
            response.success, response.message = False, "no recent joint_states"
            return response
        if self.move_to_start:
            self.hold = np.array([self.q[j] for j in self.arm_joints])
            self._send_gripper(False)
            self._set_state("moving_to_start")
        else:
            self._start_policy()
        response.success, response.message = True, f"enabled ({self.state})"
        return response

    # -- control loop ---------------------------------------------------------------------

    def _age(self, stamp) -> float:
        return (self.get_clock().now() - stamp).nanoseconds * 1e-9

    def _joints_fresh(self) -> bool:
        return self.q is not None and self._age(self.q_stamp) <= self.joint_timeout

    def _set_state(self, state: str):
        if state != self.state:
            self.get_logger().info(f"state: {state}")
        self.state = state
        self.state_pub.publish(String(data=state))

    def _start_policy(self):
        self.runner.reset(self.q)
        self.gripper_closed = None
        self.last_targets = None
        self.flip_times = []
        self._set_state("running")

    def _on_timer(self):
        if self.state in ("disabled", "tracking_error", "gripper_flipping"):
            self.state_pub.publish(String(data=self.state))  # stopped until ~/enable again
            return
        if not self._joints_fresh():
            self._set_state("stale_joint_states")
            return
        if self.state == "moving_to_start":
            self._step_to_start()
            return
        if self.runner.missing_inputs(self.inputs):
            self._set_state("waiting_for_inputs")
            self.runner.reset(self.q)  # start fresh once everything is there
            return
        stale = [
            n for n in self.fresh_inputs if self._age(self.input_stamps[n]) > self.input_timeout
        ]
        if stale:
            self._set_state("stale_inputs")
            self.runner.reset(self.q)
            return
        if self.state != "running":
            self._start_policy()
        if self.last_targets is not None:
            error = max(abs(t - self.q[j]) for t, j in zip(self.last_targets, self.arm_joints))
            if self.max_tracking_error > 0 and error > self.max_tracking_error:
                self.get_logger().error(
                    f"stopped: a joint is {error:.2f} rad away from its command "
                    f"(limit {self.max_tracking_error}). Is the arm blocked or too slow?"
                )
                self._set_state("tracking_error")
                return
        command = self.runner.step(self.q, self.qd, self.inputs)
        targets = [command.arm.get(j, self.q[j]) for j in self.arm_joints]
        self.last_targets = targets
        self.arm_pub.publish(Float64MultiArray(data=[float(t) for t in targets]))
        if command.gripper_closed is not None:
            self._send_gripper(command.gripper_closed)
        self.state_pub.publish(String(data=self.state))

    def _step_to_start(self):
        start = self.policy.start_pose()
        goal = np.array([start.get(j, self.q[j]) for j in self.arm_joints])
        max_step = START_SPEED * self.runner.velocity_scale * self.policy.control_dt
        self.hold = self.hold + np.clip(goal - self.hold, -max_step, max_step)
        self.arm_pub.publish(Float64MultiArray(data=self.hold.tolist()))
        q = np.array([self.q[j] for j in self.arm_joints])
        if np.abs(self.hold - goal).max() < 1e-6 and np.abs(q - goal).max() < START_TOLERANCE:
            self._start_policy()

    def _send_gripper(self, closed: bool):
        if self.gripper_client is None or closed == self.gripper_closed:
            return
        if (
            self.gripper_stamp is not None
            and self._age(self.gripper_stamp) < self.gripper_interval
        ):
            return
        if not self.gripper_client.server_is_ready():
            self.get_logger().warn(
                "gripper action server is not available", throttle_duration_sec=2.0
            )
            return
        goal = GripperCommand.Goal()
        goal.command.position = float(self.gripper_positions[closed])
        goal.command.max_effort = self.gripper_effort
        self.gripper_client.send_goal_async(goal)
        self.gripper_closed = closed
        self.gripper_stamp = self.get_clock().now()
        self.flip_times = [t for t in self.flip_times if self._age(t) < self.flip_window]
        self.flip_times.append(self.gripper_stamp)
        if self.max_flips > 0 and len(self.flip_times) > self.max_flips:
            self.get_logger().error(
                f"stopped: the gripper changed {len(self.flip_times)} times in "
                f"{self.flip_window:.0f} s, the policy is not holding the cube"
            )
            self._set_state("gripper_flipping")
        self.get_logger().info("gripper " + ("close" if closed else "open"))


def main(args=None):
    rclpy.init(args=args)
    node = PolicyNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
