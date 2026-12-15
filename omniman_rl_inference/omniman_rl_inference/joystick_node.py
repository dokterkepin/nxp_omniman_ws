"""Joystick for the pick policy.

    A ──► look for the cube again, then start the policy from the beginning (home, open gripper)
    B ──► disable, the arm holds its position
    X ──► look for the cube with the camera again (aruco_object ~/redetect)

Start joy_linux yourself. The button numbers are in config/joystick.yaml.
"""

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Joy
from std_srvs.srv import SetBool, Trigger


class JoystickNode(Node):
    def __init__(self):
        super().__init__("joystick")
        p = self.declare_parameter
        # no defaults: everything is set in config/joystick.yaml and the launch file
        p("enable_service", Parameter.Type.STRING)
        p("redetect_service", Parameter.Type.STRING)
        p("send_button", Parameter.Type.INTEGER)  # A
        p("stop_button", Parameter.Type.INTEGER)  # B
        p("redetect_button", Parameter.Type.INTEGER)  # X

        def param(name):
            return self.get_parameter(name).value

        self.buttons = {n: int(param(f"{n}_button")) for n in ("send", "stop", "redetect")}
        self.enable = self.create_client(SetBool, param("enable_service"))
        self.redetect = self.create_client(Trigger, param("redetect_service"))
        self.prev_buttons = []
        self.create_subscription(Joy, "/joy", self._on_joy, 10)
        self.get_logger().info("A = restart (look again, then start), B = stop, X = look again")

    def _on_joy(self, msg: Joy):
        pressed = [int(b) for b in msg.buttons]
        prev = self.prev_buttons + [0] * (len(pressed) - len(self.prev_buttons))
        if self._edge(pressed, prev, self.buttons["send"]):
            self._restart()
        if self._edge(pressed, prev, self.buttons["stop"]):
            self._call(self.enable, SetBool.Request(data=False))
        if self._edge(pressed, prev, self.buttons["redetect"]):
            self._call(self.redetect, Trigger.Request())
        self.prev_buttons = pressed

    def _restart(self):
        """Forget the old cube first, then enable: the policy starts clean on a new reading."""
        if not self.redetect.service_is_ready():
            self.get_logger().warn(f"{self.redetect.srv_name} is not available")
            return
        future = self.redetect.call_async(Trigger.Request())
        future.add_done_callback(self._on_redetected)

    def _on_redetected(self, future):
        self._on_done(future)
        self._call(self.enable, SetBool.Request(data=True))

    @staticmethod
    def _edge(now, before, index):
        return index < len(now) and now[index] == 1 and before[index] == 0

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


def main():
    rclpy.init()
    node = JoystickNode()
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
