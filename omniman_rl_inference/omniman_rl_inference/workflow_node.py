"""Pick and place with the two exported policies, one after the other.

    joystick ─► ~/enable ─► pick_policy runs (look for the cube, reach it, close on it)
                              │ gripper closed on the cube and the arm still
                              ▼
                            pick_policy stops, place_policy starts with the target from
                            config/workflow.yaml (place_target: left or right)
                              │ gripper opens (the cube is let go)
                              ▼
                            place_policy stops, the arm holds its position

~/enable true starts from the beginning (pick), false stops everything. Both policies are
policy_node instances; this node only switches between them and gives the place policy its target.

~/state (std_msgs/String): idle, pick, place, done.
"""

from __future__ import annotations

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool

from .handover import PickFinished, PlaceFinished, tool_quaternion


class WorkflowNode(Node):
    def __init__(self):
        super().__init__("workflow")
        p = self.declare_parameter
        # no defaults: everything is set in config/workflow.yaml
        p("place_target", Parameter.Type.STRING)
        p("target_left", Parameter.Type.DOUBLE_ARRAY)
        p("target_right", Parameter.Type.DOUBLE_ARRAY)
        p("gripper_joint", Parameter.Type.STRING)
        p("arm_joints", Parameter.Type.STRING_ARRAY)
        p("joint_states_topic", Parameter.Type.STRING)
        p("held_max", Parameter.Type.DOUBLE)
        p("still_tolerance", Parameter.Type.DOUBLE)
        p("still_time", Parameter.Type.DOUBLE)
        p("open_min", Parameter.Type.DOUBLE)
        p("open_delay", Parameter.Type.DOUBLE)
        p("pick_enable_service", Parameter.Type.STRING)
        p("place_enable_service", Parameter.Type.STRING)
        p("place_target_topic", Parameter.Type.STRING)
        p("base_frame", Parameter.Type.STRING)

        def param(name):
            return self.get_parameter(name).value

        self.gripper_joint = param("gripper_joint")
        self.arm_joints = list(param("arm_joints"))
        self.base_frame = param("base_frame")
        self.pick_done = PickFinished(
            float(param("held_max")), float(param("still_tolerance")), float(param("still_time"))
        )
        self.place_done = PlaceFinished(float(param("open_min")), float(param("open_delay")))

        self.state = "idle"
        self.gripper: float | None = None
        self.arm: list[float] | None = None
        self.target = None  # the place target of this run, (x, y, z)

        self.pick_enable = self.create_client(SetBool, param("pick_enable_service"))
        self.place_enable = self.create_client(SetBool, param("place_enable_service"))
        self.target_pub = self.create_publisher(PoseStamped, param("place_target_topic"), 10)
        self.state_pub = self.create_publisher(String, "~/state", 10)
        self.create_subscription(JointState, param("joint_states_topic"), self._on_joints, 10)
        self.create_service(SetBool, "~/enable", self._on_enable)
        self.create_timer(0.1, self._on_timer)
        self.get_logger().info(
            f"ready: place target '{param('place_target')}'. ~/enable true starts the pick."
        )

    # -- inputs ---------------------------------------------------------------------------

    def _on_joints(self, msg: JointState):
        index = {n: i for i, n in enumerate(msg.name)}
        try:
            self.gripper = float(msg.position[index[self.gripper_joint]])
            self.arm = [float(msg.position[index[j]]) for j in self.arm_joints]
        except (KeyError, IndexError):
            self.get_logger().warn(
                "joint_states lacks the gripper or arm joints", throttle_duration_sec=5.0
            )

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    # -- start and stop -------------------------------------------------------------------

    def _on_enable(self, request: SetBool.Request, response: SetBool.Response):
        if not request.data:
            self._call(self.pick_enable, False)
            self._call(self.place_enable, False)
            self._set_state("idle")
            response.success, response.message = True, "stopped, the arm holds its position"
            return response
        if not (self.pick_enable.service_is_ready() and self.place_enable.service_is_ready()):
            response.success = False
            response.message = "pick_policy or place_policy is not running"
            return response
        try:
            self.target = self._place_target()
        except ValueError as exc:
            response.success, response.message = False, str(exc)
            return response
        self.pick_done.reset()
        self.place_done.reset()
        self._call(self.place_enable, False)  # a run that was placing stops
        self._call(self.pick_enable, True)
        self._set_state("pick")
        response.success = True
        response.message = f"pick started, then place at {self.target}"
        return response

    def _place_target(self) -> tuple[float, float, float]:
        name = self.get_parameter("place_target").value
        if name not in ("left", "right"):
            raise ValueError(f"place_target is '{name}', it must be left or right")
        target = self.get_parameter(f"target_{name}").value
        if len(target) != 3:
            raise ValueError(f"target_{name} needs 3 numbers (x, y, z)")
        return tuple(float(v) for v in target)

    # -- the switch -----------------------------------------------------------------------

    def _on_timer(self):
        self.state_pub.publish(String(data=self.state))
        if self.gripper is None or self.arm is None:
            return
        now = self._now()
        if self.state == "pick":
            if self.pick_done.update(self.gripper, self.arm, now):
                self.get_logger().info(
                    f"cube held (gripper {self.gripper:.4f}, arm still for "
                    f"{self.pick_done.still_for(now):.1f} s): switching to place"
                )
                self._start_place()
            else:
                self.get_logger().info(
                    f"pick: gripper {self.gripper:.4f}, arm still for "
                    f"{self.pick_done.still_for(now):.1f} s",
                    throttle_duration_sec=2.0,
                )
        elif self.state == "place":
            if self.place_done.update(self.gripper, now):
                self.get_logger().info(f"cube let go (gripper {self.gripper:.4f}): place stopped")
                self._call(self.place_enable, False)
                self._set_state("done")

    def _start_place(self):
        """Stop the pick, then start the place and, once it is enabled, give it the target."""
        self._set_state("place")
        self.place_done.reset()
        stopped = self._call(self.pick_enable, False)
        if stopped is None:
            self._fail("pick_policy is not available")
            return
        stopped.add_done_callback(lambda _: self._enable_place())

    def _enable_place(self):
        future = self._call(self.place_enable, True)
        if future is None:
            self._fail("place_policy is not available")
            return
        future.add_done_callback(self._on_place_enabled)

    def _on_place_enabled(self, future):
        try:
            response = future.result()
        except Exception as exc:  # noqa: BLE001
            self._fail(f"place_policy enable failed: {exc}")
            return
        if not response.success:
            self._fail(f"place_policy did not start: {response.message}")
            return
        self._publish_target()

    def _publish_target(self):
        x, y, z = self.target
        msg = PoseStamped()
        msg.header.frame_id = self.base_frame
        msg.header.stamp = self.get_clock().now().to_msg()  # after the enable: it is not old
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = x, y, z
        o = msg.pose.orientation
        o.x, o.y, o.z, o.w = tool_quaternion(x, y)
        self.target_pub.publish(msg)
        self.get_logger().info(f"place target ({x:.3f}, {y:.3f}, {z:.3f}) sent")

    def _fail(self, text: str):
        self.get_logger().error(f"{text}: the arm holds its position")
        self._call(self.pick_enable, False)
        self._call(self.place_enable, False)
        self._set_state("idle")

    def _call(self, client, enable: bool):
        """SetBool without waiting for the answer. None if the service is not there."""
        if not client.service_is_ready():
            return None
        return client.call_async(SetBool.Request(data=enable))

    def _set_state(self, state: str):
        if state != self.state:
            self.get_logger().info(f"state: {state}")
        self.state = state
        self.state_pub.publish(String(data=state))


def main(args=None):
    rclpy.init(args=args)
    node = WorkflowNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
