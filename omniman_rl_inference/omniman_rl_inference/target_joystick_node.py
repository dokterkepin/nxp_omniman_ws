"""Move a reach target with a joystick and see it in RViz.

    /joy ──► marker (sphere, red = outside the trained area, and a box of it)
    A    ──► publish the marker position to /reach_policy/target (and enable the policy once)
    B    ──► disable the policy, the arm holds its last target

The sticks only move the marker. The arm moves after A is pressed.
"""

import numpy as np
import rclpy
from geometry_msgs.msg import Point, PointStamped
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_srvs.srv import SetBool
from visualization_msgs.msg import Marker, MarkerArray

BOX_EDGES = [
    (0, 1),
    (1, 3),
    (3, 2),
    (2, 0),
    (4, 5),
    (5, 7),
    (7, 6),
    (6, 4),
    (0, 4),
    (1, 5),
    (2, 6),
    (3, 7),
]


class TargetJoystickNode(Node):
    def __init__(self):
        super().__init__("target_joystick")
        self.declare_parameter("policy_path", "")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("target_topic", "/reach_policy/target")
        self.declare_parameter("enable_service", "/reach_policy/enable")
        self.declare_parameter("send_button", 0)  # A
        self.declare_parameter("stop_button", 1)  # B
        self.declare_parameter("axis_forward", 1)  # left stick up/down    -> x
        self.declare_parameter("axis_left", 0)  # left stick left/right -> y
        self.declare_parameter("axis_up", 4)  # right stick up/down   -> z
        self.declare_parameter("speed", 0.10)  # m/s at full stick
        self.declare_parameter("deadzone", 0.15)
        # reachable area the marker can move in (x, y, z in base_link)
        self.declare_parameter("workspace_min", [-0.25, -0.33, 0.0])
        self.declare_parameter("workspace_max", [0.45, 0.33, 0.55])

        data = np.load(self.get_parameter("policy_path").value)
        self.box_min = data["target_min"].astype(float)
        self.box_max = data["target_max"].astype(float)
        self.position = (self.box_min + self.box_max) / 2.0
        self.limit_min = np.array(self.get_parameter("workspace_min").value, dtype=float)
        self.limit_max = np.array(self.get_parameter("workspace_max").value, dtype=float)
        self.frame = self.get_parameter("base_frame").value
        self.speed = float(self.get_parameter("speed").value)
        self.deadzone = float(self.get_parameter("deadzone").value)
        self.axes = [self.get_parameter(n).value for n in ("axis_forward", "axis_left", "axis_up")]
        self.send_button = int(self.get_parameter("send_button").value)
        self.stop_button = int(self.get_parameter("stop_button").value)

        self.joy = None
        self.prev_buttons = []
        self.sent = None  # last position sent to the policy
        self.enabled = False
        self.enable_pending = False

        self.target_pub = self.create_publisher(
            PointStamped, self.get_parameter("target_topic").value, 10
        )
        self.marker_pub = self.create_publisher(MarkerArray, "/reach_target_marker", 10)
        self.enable_client = self.create_client(
            SetBool, self.get_parameter("enable_service").value
        )
        self.create_subscription(Joy, "/joy", self._on_joy, 10)
        self.dt = 1.0 / 30.0
        self.create_timer(self.dt, self._on_timer)
        self.get_logger().info(
            "A = send the target and enable, B = disable. Sticks move the marker."
        )

    # -- joystick -------------------------------------------------------------------------

    def _on_joy(self, msg: Joy):
        self.joy = msg
        pressed = [int(b) for b in msg.buttons]
        prev = self.prev_buttons + [0] * (len(pressed) - len(self.prev_buttons))
        if self._edge(pressed, prev, self.send_button):
            self._send()
        if self._edge(pressed, prev, self.stop_button):
            self._call_enable(False)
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
        msg = PointStamped()
        msg.header.frame_id = self.frame
        msg.point.x, msg.point.y, msg.point.z = (float(v) for v in self.position)
        self.target_pub.publish(msg)
        self.sent = self.position.copy()
        self.get_logger().info(f"target sent {np.round(self.position, 3).tolist()}")
        if not self.enabled:
            self._call_enable(True)

    def _call_enable(self, value: bool):
        if self.enable_pending:
            return
        if not self.enable_client.service_is_ready():
            self.get_logger().warn("reach_policy enable service is not available")
            return
        self.enable_pending = True
        request = SetBool.Request()
        request.data = value
        future = self.enable_client.call_async(request)
        future.add_done_callback(lambda f, v=value: self._on_enable_done(f, v))

    def _on_enable_done(self, future, value):
        self.enable_pending = False
        try:
            response = future.result()
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f"enable call failed: {exc}")
            return
        if response.success:
            self.enabled = value
            self.get_logger().info(response.message)
        else:
            self.get_logger().warn(response.message)

    # -- loop -----------------------------------------------------------------------------

    def _on_timer(self):
        forward, left, up = (self._axis(i) for i in self.axes)
        step = np.array([forward, left, up]) * self.speed * self.dt
        self.position = np.clip(self.position + step, self.limit_min, self.limit_max)
        self.marker_pub.publish(self._markers())

    def _markers(self) -> MarkerArray:
        now = self.get_clock().now().to_msg()

        def base(marker_id, kind):
            m = Marker()
            m.header.frame_id, m.header.stamp = self.frame, now
            m.ns, m.id, m.type, m.action = "reach_target", marker_id, kind, Marker.ADD
            m.pose.orientation.w = 1.0
            return m

        sphere = base(0, Marker.SPHERE)
        sphere.pose.position.x, sphere.pose.position.y, sphere.pose.position.z = (
            float(v) for v in self.position
        )
        sphere.scale.x = sphere.scale.y = sphere.scale.z = 0.04
        at_sent = self.sent is not None and np.linalg.norm(self.position - self.sent) < 1e-3
        inside = bool(
            np.all(self.position >= self.box_min) and np.all(self.position <= self.box_max)
        )
        if not inside:
            color = (1.0, 0.1, 0.1, 1.0)  # red: outside the area the policy was trained on
        elif at_sent:
            color = (0.1, 0.9, 0.2, 1.0)  # green: this is the position the arm was sent to
        else:
            color = (1.0, 0.6, 0.0, 1.0)  # orange: moving, not sent yet
        sphere.color.r, sphere.color.g, sphere.color.b, sphere.color.a = color

        box = base(1, Marker.LINE_LIST)
        box.scale.x = 0.004
        box.color.r = box.color.g = box.color.b = 0.8
        box.color.a = 0.8
        corners = [
            (x, y, z)
            for x in (self.box_min[0], self.box_max[0])
            for y in (self.box_min[1], self.box_max[1])
            for z in (self.box_min[2], self.box_max[2])
        ]
        for a, b in BOX_EDGES:
            for index in (a, b):
                p = Point()
                p.x, p.y, p.z = (float(v) for v in corners[index])
                box.points.append(p)
        return MarkerArray(markers=[sphere, box])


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
