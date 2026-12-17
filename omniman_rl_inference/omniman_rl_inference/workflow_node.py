"""Pick and place with the two exported policies, one after the other.

    joystick ─► ~/enable ─► pick_policy runs (look for the cube, reach it, close on it)
                              │ the pick policy closes the gripper
                              ▼
                            pick_policy stops, place_policy starts with the target from
                            config/workflow.yaml (place_target)
                              │ the place policy opens the gripper (the cube is let go)
                              ▼
                            place_policy stops, the arm holds its position

~/enable true starts from the beginning (pick), false stops everything. Both policies are
policy_node instances; this node only switches between them and gives the place policy its
target. It reads no sensors: the switch follows the gripper commands of the policies
(<policy>/gripper_closed), each after a short delay.

~/state (std_msgs/String): idle, pick, switching, place, releasing, done.
"""

from __future__ import annotations

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool

from .handover import tool_quaternion


class WorkflowNode(Node):
    def __init__(self):
        super().__init__("workflow")
        p = self.declare_parameter
        # no defaults: everything is set in config/workflow.yaml
        p("place_target", Parameter.Type.DOUBLE_ARRAY)
        p("switch_delay", Parameter.Type.DOUBLE)
        p("release_delay", Parameter.Type.DOUBLE)
        p("pick_enable_service", Parameter.Type.STRING)
        p("place_enable_service", Parameter.Type.STRING)
        p("pick_gripper_topic", Parameter.Type.STRING)
        p("place_gripper_topic", Parameter.Type.STRING)
        p("place_target_topic", Parameter.Type.STRING)
        p("base_frame", Parameter.Type.STRING)

        def param(name):
            return self.get_parameter(name).value

        self.switch_delay = float(param("switch_delay"))
        self.release_delay = float(param("release_delay"))
        self.base_frame = param("base_frame")

        self.state = "idle"
        self.target = None  # the place target of this run, (x, y, z)
        self.place_closed = False  # the place policy has closed the gripper (it holds the cube)
        self.timer = None  # the delay running before the next switch

        self.pick_enable = self.create_client(SetBool, param("pick_enable_service"))
        self.place_enable = self.create_client(SetBool, param("place_enable_service"))
        self.target_pub = self.create_publisher(PoseStamped, param("place_target_topic"), 10)
        self.state_pub = self.create_publisher(String, "~/state", 10)
        self.create_subscription(Bool, param("pick_gripper_topic"), self._on_pick_gripper, 10)
        self.create_subscription(Bool, param("place_gripper_topic"), self._on_place_gripper, 10)
        self.create_service(SetBool, "~/enable", self._on_enable)
        self.get_logger().info(
            f"ready: place target {list(param('place_target'))}. ~/enable true starts the pick."
        )

    # -- start and stop -------------------------------------------------------------------

    def _on_enable(self, request: SetBool.Request, response: SetBool.Response):
        self._cancel_timer()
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
        self.place_closed = False
        self._call(self.place_enable, False)  # a run that was placing stops
        self._call(self.pick_enable, True)
        self._set_state("pick")
        response.success = True
        response.message = f"pick started, then place at {self.target}"
        return response

    def _place_target(self) -> tuple[float, float, float]:
        target = self.get_parameter("place_target").value
        if len(target) != 3:
            raise ValueError("place_target needs 3 numbers (x, y, z)")
        return tuple(float(v) for v in target)

    # -- the switch -----------------------------------------------------------------------

    def _on_pick_gripper(self, msg: Bool):
        """The pick policy closes the gripper on the cube: it is done, place comes next."""
        if self.state == "pick" and msg.data:
            self.get_logger().info("pick closed the gripper: switching to place")
            self._set_state("switching")
            self._after(self.switch_delay, self._start_place)

    def _on_place_gripper(self, msg: Bool):
        """The place policy closes (holds the cube), then opens it: the cube is let go."""
        if self.state != "place":
            return
        if msg.data:
            self.place_closed = True
        elif self.place_closed:
            self.get_logger().info("place opened the gripper: the cube is let go")
            self._set_state("releasing")
            self._after(self.release_delay, self._stop_place)

    def _after(self, seconds: float, callback):
        self._cancel_timer()

        def fire():
            self._cancel_timer()
            callback()

        if seconds <= 0.0:
            fire()
        else:
            self.timer = self.create_timer(seconds, fire)

    def _cancel_timer(self):
        if self.timer is not None:
            self.timer.cancel()
            self.destroy_timer(self.timer)
            self.timer = None

    def _start_place(self):
        """Stop the pick, then start the place and, once it is enabled, give it the target."""
        stopped = self._call(self.pick_enable, False)
        if stopped is None:
            self._fail("pick_policy is not available")
            return
        stopped.add_done_callback(lambda _: self._enable_place())

    def _enable_place(self):
        self.place_closed = False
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
        self._set_state("place")
        self._publish_target()

    def _stop_place(self):
        self._call(self.place_enable, False)
        self._set_state("done")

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
