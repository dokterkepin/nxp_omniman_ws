"""Move a target with a joystick.

    /joy ──► the sticks move the target point (starts in the middle of the trained area)
    A    ──► publish the target to target_topic and call enable_service (true)
    B    ──► disable, the arm holds its position
    X    ──► look for the cube with the camera again (aruco_object ~/redetect)

Nothing is drawn in RViz and the target is not limited. The arm moves after A is pressed. The
same node drives a policy (target_topic /reach_policy/target, enable_service
/reach_policy/enable) or the pick and place (/pick_place/place, /pick_place/enable).
"""

import json

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_srvs.srv import SetBool, Trigger


class TargetJoystickNode(Node):
    def __init__(self):
        super().__init__("target_joystick")
        d = self.declare_parameter
        d("policy_path", "")
        d("base_frame", "base_link")
        d("target_topic", "/reach_policy/target")
        d("enable_service", "/reach_policy/enable")
        d("redetect_service", "")
        d("send_button", 0)  # A
        d("stop_button", 1)  # B
        d("redetect_button", 2)  # X
        d("axis_forward", 1)  # left stick up/down    -> x
        d("axis_left", 0)  # left stick left/right -> y
        d("axis_up", 4)  # right stick up/down   -> z
        d("speed", 0.10)  # m/s at full stick
        d("deadzone", 0.15)

        def param(name):
            return self.get_parameter(name).value

        spec = json.loads(str(np.load(param("policy_path"))["spec"]))
        target = spec["inputs"].get("target")  # a policy without a target (pick): A only enables
        if target:
            self.position = (
                np.array(target["min"], dtype=float) + np.array(target["max"], dtype=float)
            ) / 2.0
        else:
            self.position = None
        self.speed = float(param("speed"))
        self.deadzone = float(param("deadzone"))
        self.axes = [param(n) for n in ("axis_forward", "axis_left", "axis_up")]
        self.buttons = {n: int(param(f"{n}_button")) for n in ("send", "stop", "redetect")}
        self.frame = param("base_frame")
        self.target_pub = self.create_publisher(PointStamped, param("target_topic"), 10)
        self.enable = self.create_client(SetBool, param("enable_service"))
        self.redetect = (
            self.create_client(Trigger, param("redetect_service"))
            if param("redetect_service")
            else None
        )

        self.joy = None
        self.prev_buttons = []

        self.create_subscription(Joy, "/joy", self._on_joy, 10)
        self.dt = 1.0 / 30.0
        self.create_timer(self.dt, self._on_timer)
        self.get_logger().info("A = send target and enable, B = stop, X = look for the cube again")

    # -- joystick -------------------------------------------------------------------------

    def _on_joy(self, msg: Joy):
        self.joy = msg
        pressed = [int(b) for b in msg.buttons]
        prev = self.prev_buttons + [0] * (len(pressed) - len(self.prev_buttons))
        if self._edge(pressed, prev, self.buttons["send"]):
            self._send()
        if self._edge(pressed, prev, self.buttons["stop"]):
            self._stop()
        if self._edge(pressed, prev, self.buttons["redetect"]):
            self._redetect()
        self.prev_buttons = pressed

    @staticmethod
    def _edge(now, before, index):
        return index < len(now) and now[index] == 1 and before[index] == 0

    def _axis(self, index):
        if self.joy is None or index >= len(self.joy.axes):
            return 0.0
        value = float(self.joy.axes[index])
        return 0.0 if abs(value) < self.deadzone else value

    # -- actions --------------------------------------------------------------------------

    def _send(self):
        if self.position is None:
            self._call(self.enable, SetBool.Request(data=True))
            return
        msg = PointStamped()
        msg.header.frame_id = self.frame
        msg.point.x, msg.point.y, msg.point.z = (float(v) for v in self.position)
        self.target_pub.publish(msg)
        self.get_logger().info(f"target sent {np.round(self.position, 3).tolist()}")
        self._call(self.enable, SetBool.Request(data=True))

    def _stop(self):
        self._call(self.enable, SetBool.Request(data=False))

    def _redetect(self):
        if self.redetect is None:
            self.get_logger().warn("no redetect service is set")
            return
        self._call(self.redetect, Trigger.Request())

    def _call(self, client, request):
        if not client.service_is_ready():
            self.get_logger().warn(f"{client.srv_name} is not available")
            return
        client.call_async(request).add_done_callback(self._on_done)

    def _on_done(self, future):
        try:
            response = future.result()
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f"call failed: {exc}")
            return
        if response.success:
            self.get_logger().info(response.message)
        else:
            self.get_logger().warn(response.message)

    # -- loop -----------------------------------------------------------------------------

    def _on_timer(self):
        forward, left, up = (self._axis(i) for i in self.axes)
        if self.position is None:
            return
        step = np.array([forward, left, up]) * self.speed * self.dt
        self.position = self.position + step


def main():
    rclpy.init()
    node = TargetJoystickNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
