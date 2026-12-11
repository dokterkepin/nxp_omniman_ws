"""ROS 2 node that runs the trained reach policy on the real arm.

    /joint_states ──────────┐
    ~/target (PointStamped) ┴─► policy @ 30 Hz ─► /arm_group_position_controller/commands

Safety:
  * dry_run (default true): commands go to ~/command_dry_run only, the arm does not move.
  * the node does nothing until ~/enable is called with true.
  * enable is refused if the arm is far from the home pose the policy was trained around.
  * targets outside the trained range are rejected.
  * joint states older than joint_state_timeout stop the output.
  * speed is limited by the policy action (max 1 rad/s), velocity_scale can lower it further.
"""

from __future__ import annotations

import numpy as np
import rclpy
import tf2_geometry_msgs  # noqa: F401  (registers PointStamped for tf2 transforms)
from geometry_msgs.msg import PointStamped
from rclpy.duration import Duration
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import SetBool
from tf2_ros import Buffer, TransformListener

from .policy import ReachController, ReachPolicy


class ReachNode(Node):
    def __init__(self):
        super().__init__("reach_policy")
        self.declare_parameter("policy_path", "")
        self.declare_parameter("joint_states_topic", "/joint_states")
        self.declare_parameter("command_topic", "/arm_group_position_controller/commands")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("dry_run", True)
        self.declare_parameter("velocity_scale", 1.0)
        self.declare_parameter("joint_state_timeout", 0.2)
        self.declare_parameter("max_start_deviation", 0.6)

        path = self.get_parameter("policy_path").value
        if not path:
            raise RuntimeError("policy_path is empty")
        self.policy = ReachPolicy(path)
        scale = float(self.get_parameter("velocity_scale").value)
        if not 0.0 < scale <= 1.0:
            raise RuntimeError("velocity_scale must be in (0, 1]")
        self.controller = ReachController(self.policy, velocity_scale=scale)
        self.base_frame = self.get_parameter("base_frame").value
        self.dry_run = bool(self.get_parameter("dry_run").value)
        self.timeout = float(self.get_parameter("joint_state_timeout").value)
        self.max_start_dev = float(self.get_parameter("max_start_deviation").value)

        self.q = None
        self.qd = None
        self.q_stamp = None
        self.target_b = None
        self.enabled = False

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(
            JointState, self.get_parameter("joint_states_topic").value, self._on_joints, 10
        )
        self.create_subscription(PointStamped, "~/target", self._on_target, 10)
        self.create_service(SetBool, "~/enable", self._on_enable)
        topic = "~/command_dry_run" if self.dry_run else self.get_parameter("command_topic").value
        self.command_pub = self.create_publisher(Float64MultiArray, topic, 10)
        self.create_timer(self.policy.control_dt, self._on_timer)

        mode = (
            "DRY RUN, nothing is sent to the arm"
            if self.dry_run
            else f"LIVE, commands go to {topic}"
        )
        self.get_logger().info(
            f"policy loaded ({self.policy.obs_dim} inputs), {mode}. Call ~/enable to start."
        )

    # -- inputs ---------------------------------------------------------------------------

    def _on_joints(self, msg: JointState):
        index = {n: i for i, n in enumerate(msg.name)}
        try:
            q = np.array([msg.position[index[n]] for n in self.policy.joint_names])
            qd = np.array(
                [msg.velocity[index[n]] if msg.velocity else 0.0 for n in self.policy.joint_names]
            )
        except (KeyError, IndexError):
            self.get_logger().warn(
                "joint_states does not contain all arm joints", throttle_duration_sec=2.0
            )
            return
        self.q, self.qd = q, qd
        self.q_stamp = self.get_clock().now()

    def _on_target(self, msg: PointStamped):
        try:
            if msg.header.frame_id and msg.header.frame_id != self.base_frame:
                msg = self.tf_buffer.transform(msg, self.base_frame, timeout=Duration(seconds=0.2))
        except Exception as exc:  # tf2 raises several exception types
            self.get_logger().warn(f"cannot transform target to {self.base_frame}: {exc}")
            return
        target = np.array([msg.point.x, msg.point.y, msg.point.z])
        if not self.controller.target_in_range(target):
            self.get_logger().warn(
                f"target {np.round(target, 3).tolist()} is outside the trained range "
                f"{self.policy.target_min.tolist()} .. {self.policy.target_max.tolist()}, ignored"
            )
            return
        self.target_b = target
        self.get_logger().info(f"new target {np.round(target, 3).tolist()} in {self.base_frame}")

    def _on_enable(self, request: SetBool.Request, response: SetBool.Response):
        if not request.data:
            self.enabled = False
            response.success, response.message = True, "disabled, the arm holds its last target"
            return response
        if not self._joints_fresh():
            response.success, response.message = False, "no recent joint_states"
            return response
        deviation = float(np.abs(self.q - self.policy.default_q).max())
        if deviation > self.max_start_dev:
            response.success = False
            response.message = (
                f"arm is {deviation:.2f} rad from the home pose {self.policy.default_q.tolist()}, "
                f"move it closer (limit {self.max_start_dev} rad) before enabling"
            )
            return response
        self.controller.reset(self.q)
        self.enabled = True
        response.success, response.message = True, "enabled"
        return response

    # -- control loop ---------------------------------------------------------------------

    def _joints_fresh(self) -> bool:
        if self.q is None:
            return False
        return (self.get_clock().now() - self.q_stamp).nanoseconds * 1e-9 <= self.timeout

    def _on_timer(self):
        if not self.enabled:
            return
        if not self._joints_fresh():
            self.get_logger().warn(
                "joint_states too old, not sending commands", throttle_duration_sec=1.0
            )
            return
        if self.target_b is None:
            return
        command = self.controller.step(self.q, self.qd, self.target_b)
        self.command_pub.publish(Float64MultiArray(data=command.tolist()))


def main(args=None):
    rclpy.init(args=args)
    node = ReachNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
